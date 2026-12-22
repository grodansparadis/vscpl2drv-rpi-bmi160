// rpi-bmi160.cpp:
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// ----------------------------------------------------------------------------
//  The main driver class of the IMU driver. It finds the chips of the
//  driver (CImu::chipList()), reads each at the configured interval (an
//  average of one or more samples) and sends the acceleration, the angular
//  rate, the pitch, roll and tilt angles and the chip temperature to the
//  host as measurement events.
// ----------------------------------------------------------------------------

#include <fstream>
#include <chrono>
#include <cmath>
#include <set>
#include <thread>
#include <iostream>
#include <string>

#include <limits.h>
#include <stdlib.h>
#include <string.h>

#include <sys/stat.h>
#include <sys/types.h>
#include <glob.h>
#include <unistd.h>

#include <vscp.h>
#include <vscphelper.h>

#include "spdlog/async.h"
#include "spdlog/sinks/rotating_file_sink.h"
#include "spdlog/sinks/stdout_color_sinks.h"

#include "rpi-bmi160.h"

// Read an optional value from the configuration. A value of the wrong type or
// out of range is logged and the default is kept.
template<typename T>
static void
readConfigValue(const json &j, const char *name, T &value)
{
  if (!j.contains(name)) {
    return;
  }
  try {
    value = j[name].get<T>();
  }
  catch (const std::exception &ex) {
    spdlog::error("ReadConfig: Failed to read '{}' Error='{}'", name, ex.what());
  }
}

// Read a byte (0-255) from the configuration
static void
readConfigByte(const json &j, const char *name, uint8_t &value)
{
  int v = value;
  readConfigValue(j, name, v);
  if ((v < 0) || (v > 255)) {
    spdlog::error("ReadConfig: '{}' must be 0-255, is {}. {} is used.", name, v, value);
    return;
  }
  value = static_cast<uint8_t>(v);
}

// Read an I2C address: a number (16) or a string ("0x10", "16")
static void
readConfigAddress(const json &j, const char *name, uint8_t &value)
{
  if (!j.contains(name)) {
    return;
  }
  long v = -1;
  if (j[name].is_number_integer()) {
    v = j[name].get<long>();
  }
  else if (j[name].is_string()) {
    std::string str = j[name].get<std::string>();
    char *pend      = NULL;
    v               = strtol(str.c_str(), &pend, 0);
    if ((NULL == pend) || (0 != *pend) || str.empty()) {
      v = -1;
    }
  }
  if ((v < 0x03) || (v > 0x77)) {
    spdlog::error("ReadConfig: '{}' must be an I2C address (0x03-0x77). 0x{:02X} is used.", name, value);
    return;
  }
  value = static_cast<uint8_t>(v);
}

// Where a sensor is, for the log: "/dev/i2c-1 at 0x68", "/dev/spidev0.0", ...
static std::string
describeWhere(const imu_where_t &w)
{
  if (0 == w.device.rfind(IMU_SPIDEV, 0)) {
    return (CImu::hasGyroBus() && !w.gyroDevice.empty()) ? w.device + " (gyroscope " + w.gyroDevice + ")" : w.device;
  }
  if (CImu::hasGyroBus()) {
    return fmt::format("{} at 0x{:02X} (gyroscope 0x{:02X})", w.device, w.address, w.gyroAddress);
  }
  return fmt::format("{} at 0x{:02X}", w.device, w.address);
}

// The measurements: configuration name, VSCP type and default sensor index
static const struct {
  const char *name;
  uint16_t type;
  uint8_t index;
} g_measurements[MEAS_COUNT] = {
  { "acceleration-x", VSCP_TYPE_MEASUREMENT_ACCELERATION, 0 },
  { "acceleration-y", VSCP_TYPE_MEASUREMENT_ACCELERATION, 1 },
  { "acceleration-z", VSCP_TYPE_MEASUREMENT_ACCELERATION, 2 },
  { "angular-rate-x", VSCP_TYPE_MEASUREMENT_FREQUENCY, 0 },
  { "angular-rate-y", VSCP_TYPE_MEASUREMENT_FREQUENCY, 1 },
  { "angular-rate-z", VSCP_TYPE_MEASUREMENT_FREQUENCY, 2 },
  { "pitch", VSCP_TYPE_MEASUREMENT_ANGLE, 3 },
  { "roll", VSCP_TYPE_MEASUREMENT_ANGLE, 4 },
  { "tilt", VSCP_TYPE_MEASUREMENT_ANGLE, 5 },
  { "temperature", VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6 },
};

// Read the "measurements" object: for each measurement "enable", "index"
// and "guid-id". Measurements that are not in it are kept.
static void
readConfigMeasurements(const json &j, measurement_t *pmeas)
{
  if (!j.contains("measurements")) {
    return;
  }
  const json &jm = j["measurements"];
  if (!jm.is_object()) {
    spdlog::error("ReadConfig: 'measurements' must be an object.");
    return;
  }
  for (auto it = jm.begin(); it != jm.end(); ++it) {
    int id = -1;
    for (int i = 0; i < MEAS_COUNT; i++) {
      if (it.key() == g_measurements[i].name) {
        id = i;
      }
    }
    if (id < 0) {
      spdlog::error("ReadConfig: '{}' is not a measurement (acceleration-x, acceleration-y, acceleration-z, "
                    "angular-rate-x, angular-rate-y, angular-rate-z, pitch, roll, tilt or temperature).",
                    it.key());
      continue;
    }
    const json &jv = it.value();
    if (jv.is_boolean()) {
      // "tilt" : false is short for { "enable" : false }
      pmeas[id].bEnable = jv.get<bool>();
      continue;
    }
    if (!jv.is_object()) {
      spdlog::error("ReadConfig: measurement '{}' must be an object.", it.key());
      continue;
    }
    readConfigValue(jv, "enable", pmeas[id].bEnable);
    readConfigByte(jv, "index", pmeas[id].index);
    int guidId = pmeas[id].guidId;
    readConfigValue(jv, "guid-id", guidId);
    if ((guidId < -1) || (guidId > 0xFFFF)) {
      spdlog::error("ReadConfig: 'guid-id' of '{}' must be -1 (the driver GUID) or 0-65535.", it.key());
    }
    else {
      pmeas[id].guidId = guidId;
    }
  }
}

// The driver's logger is the default spdlog logger of the library. When an
// instance is closed it is replaced by one without sinks, so a later
// instance in the same process (a driver restart, a failed open followed by
// a new one) can log and set up its own. spdlog::shutdown() is not used: it
// would destroy the thread pool another instance may still use.
static void
releaseLogger(void)
{
  spdlog::drop("logger");
  spdlog::drop("vscpl2drv-rpi-bmi160-idle");
  spdlog::set_default_logger(std::make_shared<spdlog::logger>("vscpl2drv-rpi-bmi160-idle"));
}

// Forward declaration of worker thread
void *
workerThread(void *pData);

////////////////////////////////////////////////////////////////////////////////
// Constructor
//

CBmi160Drv::CBmi160Drv(void)
{
  m_bQuit = false;

  vscp_clearVSCPFilter(&m_rxfilter); // Accept all events

  m_workerThread = 0;
  m_bDebug       = false;
  m_bWriteEnable = false;
  m_maxQueueSize = MAX_ITEMS_IN_QUEUE;

  // Initialise semaphores
  sem_init(&m_semSendQueue, 0, 0);
  sem_init(&m_semReceiveQueue, 0, 0);

  // Initialise mutexes
  pthread_mutex_init(&m_mutexSendQueue, NULL);
  pthread_mutex_init(&m_mutexReceiveQueue, NULL);

  // Setting up logging defaults
  m_bConsoleLogEnable = true;
  m_consoleLogLevel   = spdlog::level::info;
  m_consoleLogPattern = "[vscpl2drv-rpi-bmi160: %c] [%^%l%$] %v";

  m_bEnableFileLog   = false;
  m_fileLogLevel     = spdlog::level::info;
  m_fileLogPattern   = "[vscpl2drv-rpi-bmi160: %c] [%^%l%$] %v";
  m_path_to_log_file = "/tmp/vscpl2drv-rpi-bmi160.log";
  m_max_log_size     = 5242880; // 5 MB
  m_max_log_files    = 7;

  // Init logging pool
  if (nullptr == spdlog::thread_pool()) {
    spdlog::init_thread_pool(8192, 1);
  }

  // Flush log every five seconds
  spdlog::flush_every(std::chrono::seconds(5));

  ////////////////////////////////////////////////////////
  //      Log files are configured in doLoadConfig      //
  ////////////////////////////////////////////////////////

  // Sensor defaults
  m_interval              = 60;
  m_vscpClass             = VSCP_CLASS1_MEASUREMENT;
  m_coding                = measurementCoding::FLOAT;
  m_temperatureUnit       = UNIT_CELSIUS;
  m_index                 = 0;
  m_zone                  = 0;
  m_subzone               = 0;
  m_angleUnit             = UNIT_DEGREE;
  m_rateUnit              = UNIT_RPM;
  m_temperatureCorrection = 0;
  m_average               = 1;
  for (int i = 0; i < MEAS_COUNT; i++) {
    m_meas[i].bEnable = true;
    m_meas[i].index   = g_measurements[i].index;
    m_meas[i].guidId  = -1;
  }
  // ±4 g: room for shaking, and 0.12 mg resolution (16 bits) for the
  // angles. ±2000 °/s: no turn is too fast, and 0.06 °/s resolution.
  m_settings.accelRange = 4;
  m_settings.gyroRange  = 2000;
  m_spiSpeed            = BMI160DRV_SPI_SPEED;
  m_bAutodetect         = true;
  m_bReportErrors       = true;
  m_j_sensors           = json::array();
}

////////////////////////////////////////////////////////////////////////////////
// Destructor
//

CBmi160Drv::~CBmi160Drv(void)
{
  close();

  sem_destroy(&m_semSendQueue);
  sem_destroy(&m_semReceiveQueue);

  pthread_mutex_destroy(&m_mutexSendQueue);
  pthread_mutex_destroy(&m_mutexReceiveQueue);

  // Clear send queue
  while (!m_sendQueue.empty()) {
    vscpEvent *pEvent = m_sendQueue.front();
    m_sendQueue.pop_front();
    vscp_deleteEvent_v2(&pEvent);
  }

  // Clear receive queue
  while (!m_receiveQueue.empty()) {
    vscpEvent *pEvent = m_receiveQueue.front();
    m_receiveQueue.pop_front();
    vscp_deleteEvent_v2(&pEvent);
  }
}

////////////////////////////////////////////////////////////////////////////////
// open
//

int
CBmi160Drv::open(std::string &path, const uint8_t *pguid)
{
  int rv;

  // Must have a valid GUID
  if (NULL == pguid) {
    return VSCP_ERROR_PARAMETER;
  }

  // Set GUID
  m_guid.getFromArray(pguid);

  // Save path for config file
  m_path = path;

  // Read configuration file
  if (VSCP_ERROR_SUCCESS != (rv = doLoadConfig(path))) {
    spdlog::error("[vscpl2drv-rpi-bmi160] Failed to load configuration file.");
    return rv;
  }

  // Open the sensors
  if (0 == openSensors()) {
    spdlog::critical("[vscpl2drv-rpi-bmi160] No {} found. Check the wiring, that I2C (or SPI) is enabled and the "
                     "'sensors' and 'autodetect' settings.",
                     CImu::chipList());
    closeSensors();
    releaseLogger();
    return VSCP_ERROR_INIT_FAIL;
  }

  // Start the worker thread
  if (VSCP_ERROR_SUCCESS != start()) {
    spdlog::critical("[vscpl2drv-rpi-bmi160] Failed to start driver.");
    closeSensors();
    releaseLogger();
    return VSCP_ERROR_INIT_FAIL;
  }

  // Everything is OK
  m_bQuit = false;

  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////////////////
// close
//

int
CBmi160Drv::close(void)
{
  // Do nothing if already terminated
  if (m_bQuit) {
    releaseLogger();
    return VSCP_ERROR_SUCCESS;
  }

  // Stop the worker thread
  stop();

  closeSensors();

  releaseLogger();

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// doLoadConfig
//

int
CBmi160Drv::doLoadConfig(std::string &path)
{
  // Take away possible whitespace
  vscp_trim(path);

  // If first character of path is "{" we expect path to be a JSON
  // configuration string for us to parse
  if ('{' == path.at(0)) {
    spdlog::info("Configuration appears to be a JSON string.");
    try {
      m_j_config = json::parse(path);
    }
    catch (const json::parse_error &) {
      spdlog::critical("Failed to parse JSON configuration.");
      return VSCP_ERROR_PARSING;
    }
    catch (std::exception &e) {
      spdlog::critical("Failed to parse configuration. Exception='{}'", e.what());
      return VSCP_ERROR_PARSING;
    }
    catch (...) {
      spdlog::critical("Failed to parse configuration due to unknown error.");
      return VSCP_ERROR_PARSING;
    }
  }
  // If path is a file read it
  else if (vscp_fileExists(path)) {
    spdlog::info("Configuration appears to be a file.");
    try {
      std::ifstream in(path, std::ifstream::in);
      in >> m_j_config;
    }
    catch (const json::parse_error &) {
      spdlog::critical("Failed to parse JSON configuration.");
      return VSCP_ERROR_PARSING;
    }
    catch (std::exception &e) {
      spdlog::critical("Failed to parse configuration. Exception='{}'", e.what());
      return VSCP_ERROR_PARSING;
    }
    catch (...) {
      spdlog::critical("Failed to parse configuration due to unknown error.");
      return VSCP_ERROR_PARSING;
    }
  }
  else {
    // Configuration file does not exist
    return VSCP_ERROR_PARAMETER;
  }

  // Enable extra debug output
  if (m_j_config.contains("debug")) {
    try {
      m_bDebug = m_j_config["debug"].get<bool>();
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'debug' Error='{0}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'debug' due to unknown error.");
    }
  }
  else {
    spdlog::warn("ReadConfig: Failed to read 'debug' Defaults will be used.");
  }

  // write
  if (m_j_config.contains("write")) {
    try {
      m_bWriteEnable = m_j_config["write"].get<bool>();
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'write' Error='{0}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'write' due to unknown error.");
    }
  }
  else {
    spdlog::warn("ReadConfig: Failed to read 'write' Defaults will be used.");
  }

  // Receive filter
  if (m_j_config.contains("rx-filter")) {
    try {
      std::string filter = m_j_config["rx-filter"].get<std::string>();
      if (!vscp_readFilterFromString(&m_rxfilter, filter.c_str())) {
        spdlog::error("ReadConfig: Failed to parse 'rx-filter' filter='{}'", filter);
      }
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'rx-filter' Error='{}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'rx-filter' due to unknown error.");
    }
  }
  else {
    spdlog::warn("ReadConfig: Failed to read 'rx-filter' Defaults will be used.");
  }

  // Max queue size
  if (m_j_config.contains("max-queue-size")) {
    try {
      m_maxQueueSize = m_j_config["max-queue-size"].get<uint16_t>();
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'max-queue-size' Error='{}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'max-queue-size' due to unknown error.");
    }
  }

  // Measurement interval in seconds
  readConfigValue(m_j_config, "interval", m_interval);
  if (m_interval < BMI160DRV_MIN_INTERVAL) {
    spdlog::error("ReadConfig: 'interval' must be at least {} s.", BMI160DRV_MIN_INTERVAL);
    m_interval = BMI160DRV_MIN_INTERVAL;
  }

  // Class of the measurement events
  int vscpClass = m_vscpClass;
  readConfigValue(m_j_config, "vscp-class", vscpClass);
  switch (vscpClass) {
    case VSCP_CLASS1_MEASUREMENT:
    case VSCP_CLASS1_MEASUREMENT64:
    case VSCP_CLASS1_MEASUREZONE:
    case VSCP_CLASS1_MEASUREMENT32:
    case VSCP_CLASS2_MEASUREMENT_STR:
    case VSCP_CLASS2_MEASUREMENT_FLOAT:
      m_vscpClass = static_cast<uint16_t>(vscpClass);
      break;
    default:
      spdlog::error("ReadConfig: 'vscp-class' {} is not supported (10, 60, 65, 70, 1040 or 1060). 10 is used.",
                    vscpClass);
      m_vscpClass = VSCP_CLASS1_MEASUREMENT;
      break;
  }

  // Data coding of CLASS1.MEASUREMENT
  std::string coding = "float";
  readConfigValue(m_j_config, "coding", coding);
  vscp_makeLower(coding);
  if ("float" == coding) {
    m_coding = measurementCoding::FLOAT;
  }
  else if ("string" == coding) {
    m_coding = measurementCoding::STRING;
  }
  else if ("normalized" == coding) {
    m_coding = measurementCoding::NORMALIZED;
  }
  else {
    spdlog::error("ReadConfig: 'coding' must be float, string or normalized. float is used.");
    m_coding = measurementCoding::FLOAT;
  }

  // Unit of the temperature
  std::string unit = "C";
  readConfigValue(m_j_config, "temperature-unit", unit);
  vscp_makeUpper(unit);
  if (("C" == unit) || ("CELSIUS" == unit)) {
    m_temperatureUnit = UNIT_CELSIUS;
  }
  else if (("K" == unit) || ("KELVIN" == unit)) {
    m_temperatureUnit = UNIT_KELVIN;
  }
  else if (("F" == unit) || ("FAHRENHEIT" == unit)) {
    m_temperatureUnit = UNIT_FAHRENHEIT;
  }
  else {
    spdlog::error("ReadConfig: 'temperature-unit' must be C, K or F. C is used.");
    m_temperatureUnit = UNIT_CELSIUS;
  }

  readConfigByte(m_j_config, "index", m_index);
  readConfigByte(m_j_config, "zone", m_zone);
  readConfigByte(m_j_config, "subzone", m_subzone);
  // Unit of the angles
  std::string aunit = "degree";
  readConfigValue(m_j_config, "angle-unit", aunit);
  vscp_makeLower(aunit);
  if (("degree" == aunit) || ("deg" == aunit)) {
    m_angleUnit = UNIT_DEGREE;
  }
  else if (("radian" == aunit) || ("rad" == aunit)) {
    m_angleUnit = UNIT_RADIAN;
  }
  else {
    spdlog::error("ReadConfig: 'angle-unit' must be degree or radian. degree is used.");
    m_angleUnit = UNIT_DEGREE;
  }
  // Unit of the angular rates
  std::string runit = "rpm";
  readConfigValue(m_j_config, "angular-rate-unit", runit);
  vscp_makeLower(runit);
  if ("rpm" == runit) {
    m_rateUnit = UNIT_RPM;
  }
  else if (("hz" == runit) || ("hertz" == runit)) {
    m_rateUnit = UNIT_HERTZ;
  }
  else {
    spdlog::error("ReadConfig: 'angular-rate-unit' must be rpm or Hz. rpm is used.");
    m_rateUnit = UNIT_RPM;
  }

  readConfigValue(m_j_config, "temperature-correction", m_temperatureCorrection);
  readConfigMeasurements(m_j_config, m_meas);

  // How the sensors measure
  int range = m_settings.accelRange;
  readConfigValue(m_j_config, "range", range);
  if (!CImu::isValidAccelRange(range)) {
    spdlog::error("ReadConfig: 'range' must be {} (g). {} is used.", CImu::accelRanges(), m_settings.accelRange);
  }
  else {
    m_settings.accelRange = range;
  }
  int gyroRange = m_settings.gyroRange;
  readConfigValue(m_j_config, "gyro-range", gyroRange);
  if (!CImu::isValidGyroRange(gyroRange)) {
    spdlog::error("ReadConfig: 'gyro-range' must be 125, 250, 500, 1000 or 2000 (°/s). {} is used.",
                  m_settings.gyroRange);
  }
  else {
    m_settings.gyroRange = gyroRange;
  }
  int average = m_average;
  readConfigValue(m_j_config, "average", average);
  if ((average < 1) || (average > BMI160DRV_MAX_AVERAGE)) {
    spdlog::error("ReadConfig: 'average' must be 1-{} (samples). {} is used.", BMI160DRV_MAX_AVERAGE, m_average);
  }
  else {
    m_average = average;
  }
  readConfigValue(m_j_config, "spi-speed", m_spiSpeed);

  readConfigValue(m_j_config, "autodetect", m_bAutodetect);
  readConfigValue(m_j_config, "autodetect-devices", m_autodetectDevices);
  readConfigValue(m_j_config, "report-errors", m_bReportErrors);

  if (m_j_config.contains("sensors")) {
    if (m_j_config["sensors"].is_array()) {
      m_j_sensors = m_j_config["sensors"];
    }
    else {
      spdlog::error("ReadConfig: 'sensors' must be a list.");
    }
  }

  ///////////////////////////////////////////////////////////////////////////
  //                             Logging
  ///////////////////////////////////////////////////////////////////////////

  if (m_j_config.contains("logging") && m_j_config["logging"].is_object()) {

    json j = m_j_config["logging"];

    // Logging: file-enable-log
    if (j.contains("file-enable-log")) {
      try {
        m_bEnableFileLog = j["file-enable-log"].get<bool>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-enable-log' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-enable-log' due to unknown error.");
      }
    }

    // Logging: file-log-level
    if (j.contains("file-log-level")) {
      std::string str;
      try {
        str = j["file-log-level"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-log-level' Error='{0}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-log-level' due to unknown error.");
      }
      vscp_makeLower(str);
      if (std::string::npos != str.find("off")) {
        m_fileLogLevel = spdlog::level::off;
      }
      else if (std::string::npos != str.find("critical")) {
        m_fileLogLevel = spdlog::level::critical;
      }
      else if (std::string::npos != str.find("err")) {
        m_fileLogLevel = spdlog::level::err;
      }
      else if (std::string::npos != str.find("warn")) {
        m_fileLogLevel = spdlog::level::warn;
      }
      else if (std::string::npos != str.find("info")) {
        m_fileLogLevel = spdlog::level::info;
      }
      else if (std::string::npos != str.find("debug")) {
        m_fileLogLevel = spdlog::level::debug;
      }
      else if (std::string::npos != str.find("trace")) {
        m_fileLogLevel = spdlog::level::trace;
      }
      else {
        spdlog::error("ReadConfig: LOGGING 'file-log-level' has invalid value [{}]. Default value used.", str);
      }
    }

    // Logging: file-pattern
    if (j.contains("file-pattern")) {
      try {
        m_fileLogPattern = j["file-pattern"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-pattern' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-pattern' due to unknown error.");
      }
    }

    // Logging: file-path
    if (j.contains("file-path")) {
      try {
        m_path_to_log_file = j["file-path"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-path' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-path' due to unknown error.");
      }
    }

    // Logging: file-max-size
    if (j.contains("file-max-size")) {
      try {
        m_max_log_size = j["file-max-size"].get<uint32_t>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-max-size' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-max-size' due to unknown error.");
      }
    }

    // Logging: file-max-files
    if (j.contains("file-max-files")) {
      try {
        m_max_log_files = j["file-max-files"].get<uint16_t>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-max-files' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-max-files' due to unknown error.");
      }
    }

    // Logging: console-enable-log
    if (j.contains("console-enable-log")) {
      try {
        m_bConsoleLogEnable = j["console-enable-log"].get<bool>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'console-enable-log' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'console-enable-log' due to unknown error.");
      }
    }

    // Logging: console-log-level
    if (j.contains("console-log-level")) {
      std::string str;
      try {
        str = j["console-log-level"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'console-log-level' Error='{0}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'console-log-level' due to unknown error.");
      }
      vscp_makeLower(str);
      if (std::string::npos != str.find("off")) {
        m_consoleLogLevel = spdlog::level::off;
      }
      else if (std::string::npos != str.find("critical")) {
        m_consoleLogLevel = spdlog::level::critical;
      }
      else if (std::string::npos != str.find("err")) {
        m_consoleLogLevel = spdlog::level::err;
      }
      else if (std::string::npos != str.find("warn")) {
        m_consoleLogLevel = spdlog::level::warn;
      }
      else if (std::string::npos != str.find("info")) {
        m_consoleLogLevel = spdlog::level::info;
      }
      else if (std::string::npos != str.find("debug")) {
        m_consoleLogLevel = spdlog::level::debug;
      }
      else if (std::string::npos != str.find("trace")) {
        m_consoleLogLevel = spdlog::level::trace;
      }
      else {
        spdlog::error("ReadConfig: LOGGING 'console-log-level' has invalid value [{}]. Default value used.", str);
      }
    }

    // Logging: console-pattern
    if (j.contains("console-pattern")) {
      try {
        m_consoleLogPattern = j["console-pattern"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'console-pattern' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'console-pattern' due to unknown error.");
      }
    }

  } // Logging
  else {
    spdlog::info("ReadConfig: No logging has been setup.");
  }

  ///////////////////////////////////////////////////////////////////////////
  //                          Setup logger
  ///////////////////////////////////////////////////////////////////////////

  // Console log
  auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();

  if (m_bConsoleLogEnable) {
    console_sink->set_level(m_consoleLogLevel);
    console_sink->set_pattern(m_consoleLogPattern);
  }
  else {
    // If disabled set to off
    console_sink->set_level(spdlog::level::off);
  }

  std::vector<spdlog::sink_ptr> sinks{ console_sink };

  // The file log, if it is enabled. A log file that cannot be opened must not
  // stop the driver (spdlog throws): it then logs to the console only.
  std::string fileLogError;
  if (m_bEnableFileLog) {
    try {
      auto rotating_file_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(m_path_to_log_file.c_str(),
                                                                                       m_max_log_size,
                                                                                       m_max_log_files);
      rotating_file_sink->set_level(m_fileLogLevel);
      rotating_file_sink->set_pattern(m_fileLogPattern);
      sinks.push_back(rotating_file_sink);
    }
    catch (const std::exception &ex) {
      fileLogError = ex.what();
    }
  }
  auto logger = std::make_shared<spdlog::async_logger>("logger",
                                                       sinks.begin(),
                                                       sinks.end(),
                                                       spdlog::thread_pool(),
                                                       spdlog::async_overflow_policy::block);
  // The sinks have the levels: the logger passes everything to them
  logger->set_level(spdlog::level::trace);
  spdlog::drop("logger"); // From an earlier configuration of this or another instance
  spdlog::register_logger(logger);
  spdlog::set_default_logger(logger);

  if (!fileLogError.empty()) {
    // Shown on the console even when the console log is off
    fprintf(stderr, "[vscpl2drv-rpi-bmi160] No log file: %s\n", fileLogError.c_str());
    spdlog::error("No log file: {}", fileLogError);
  }

  spdlog::debug("Read configuration.");

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// doSaveConfig
//

int
CBmi160Drv::doSaveConfig(void)
{
  // The driver has no settings that can be changed remotely
  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////////////////
// start
//

int
CBmi160Drv::start(void)
{
  spdlog::debug("[vscpl2drv-rpi-bmi160] Starting worker thread...");

  m_bQuit = false;

  if (pthread_create(&m_workerThread, NULL, workerThread, this)) {
    spdlog::error("[vscpl2drv-rpi-bmi160] Unable to start the worker thread.");
    return VSCP_ERROR_ERROR;
  }

  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////////////////
// stop
//

int
CBmi160Drv::stop(void)
{
  // Tell the thread it's time to quit
  m_bQuit = true;

  spdlog::debug("[vscpl2drv-rpi-bmi160] Terminating worker thread.");

  // Wait for thread to finish and clean up
  if (!m_workerThread) { // Check if thread was created
    // Not started
    return VSCP_ERROR_SUCCESS;
  }
  pthread_join(m_workerThread, NULL);
  m_workerThread = 0; // Reset thread ID

  spdlog::debug("[vscpl2drv-rpi-bmi160] Terminated worker thread.");

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// restart
//

int
CBmi160Drv::restart(void)
{
  if (VSCP_ERROR_SUCCESS != stop()) {
    spdlog::warn("[vscpl2drv-rpi-bmi160] Failed to stop driver.");
  }

  if (VSCP_ERROR_SUCCESS != start()) {
    spdlog::warn("[vscpl2drv-rpi-bmi160] Failed to start driver.");
  }

  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////
// addEvent2SendQueue
//
//  Add event to send queue (host --> driver --> device)
//

int
CBmi160Drv::addEvent2SendQueue(const vscpEvent *pEvent)
{
  pthread_mutex_lock(&m_mutexSendQueue);
  if (m_maxQueueSize && (m_sendQueue.size() >= m_maxQueueSize)) {
    pthread_mutex_unlock(&m_mutexSendQueue);
    spdlog::warn("[vscpl2drv-rpi-bmi160] Send queue full, dropping event.");
    return VSCP_ERROR_FIFO_FULL;
  }
  m_sendQueue.push_back((vscpEvent *) pEvent);
  sem_post(&m_semSendQueue);
  pthread_mutex_unlock(&m_mutexSendQueue);
  return VSCP_ERROR_SUCCESS;
}

//////////////////////////////////////////////////////////////////////
// addEvent2ReceiveQueue
//
//  Add event to receive queue (device --> driver --> host)
//

int
CBmi160Drv::addEvent2ReceiveQueue(const vscpEvent *pEvent)
{
  pthread_mutex_lock(&m_mutexReceiveQueue);
  if (m_maxQueueSize && (m_receiveQueue.size() >= m_maxQueueSize)) {
    pthread_mutex_unlock(&m_mutexReceiveQueue);
    spdlog::warn("[vscpl2drv-rpi-bmi160] Receive queue full, dropping event.");
    return VSCP_ERROR_FIFO_FULL;
  }
  m_receiveQueue.push_back((vscpEvent *) pEvent);
  pthread_mutex_unlock(&m_mutexReceiveQueue);
  sem_post(&m_semReceiveQueue);
  return VSCP_ERROR_SUCCESS;
}

//////////////////////////////////////////////////////////////////////
// addEvent2ReceiveQueue
//

int
CBmi160Drv::addEvent2ReceiveQueue(vscpEventEx &ex)
{
  vscpEvent *pev = new vscpEvent();
  if (NULL == pev) {
    spdlog::error("[vscpl2drv-rpi-bmi160] addEvent2ReceiveQueue - Unable to allocate event storage.");
    return VSCP_ERROR_MEMORY;
  }

  pev->pdata = NULL;

  if (!vscp_convertEventExToEvent(pev, &ex)) {
    spdlog::error("[vscpl2drv-rpi-bmi160] Failed to convert event from ex to ev.");
    vscp_deleteEvent(pev);
    return VSCP_ERROR_ERROR;
  }

  // The rx-filter is for events from the host: the driver's own events
  // always go to the host
  if (VSCP_ERROR_SUCCESS != addEvent2ReceiveQueue(pev)) {
    vscp_deleteEvent(pev);
    return VSCP_ERROR_FIFO_FULL;
  }

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// openSensors
//

size_t
CBmi160Drv::openSensors(void)
{
  closeSensors();

  std::set<std::string> used; // Bus and address pairs already in use
  std::set<uint8_t> indexes;  // Sensor indexes already in use
  auto now = std::chrono::steady_clock::now();

  auto initSensor = [&](sensor_t &sensor) {
    sensor.where.address         = CImu::defaultAddress(IMU_CHIP_AUTO);
    sensor.where.gyroAddress     = CImu::defaultGyroAddress(IMU_CHIP_AUTO);
    sensor.chip                  = IMU_CHIP_AUTO;
    sensor.index                 = m_index;
    sensor.zone                  = m_zone;
    sensor.subzone               = m_subzone;
    sensor.temperatureCorrection = m_temperatureCorrection;
    for (int i = 0; i < MEAS_COUNT; i++) {
      sensor.meas[i] = m_meas[i];
    }
    sensor.bAutodetected = false;
    sensor.bLostReported = false;
    sensor.bDue          = false;
    sensor.bMeasuring    = false;
    sensor.samples       = 0;
    for (double &s : sensor.sum) {
      s = 0;
    }
    memset(&sensor.last, 0, sizeof(sensor.last));
    // The first sample when the chip has measured
    sensor.readyAt = now + std::chrono::milliseconds(BMI160DRV_START_MS);
    sensor.psensor = NULL;
  };

  auto where = [](const sensor_t &sensor) { return describeWhere(sensor.where); };

  // The configured sensors
  for (const json &j : m_j_sensors) {
    if (!j.is_object()) {
      spdlog::error("[vscpl2drv-rpi-bmi160] A sensor must be an object: {}", j.dump());
      continue;
    }
    if (!j.value("enable", true)) {
      continue;
    }

    sensor_t sensor;
    initSensor(sensor);
    sensor.where.device = j.value("device", std::string());
    if (sensor.where.device.empty()) {
      spdlog::error("[vscpl2drv-rpi-bmi160] A sensor has no 'device': {}", j.dump());
      continue;
    }
    std::string chip = "auto";
    readConfigValue(j, "chip", chip);
    if (!CImu::chipFromName(chip, sensor.chip)) {
      spdlog::error("[vscpl2drv-rpi-bmi160] Sensor on {}: 'chip' must be {}.", sensor.where.device, CImu::chipNames());
      continue;
    }
    // The default address is the chip's first one
    sensor.where.address = CImu::defaultAddress(sensor.chip);
    readConfigAddress(j, "address", sensor.where.address);
    if (CImu::hasGyroBus()) {
      sensor.where.gyroAddress = CImu::defaultGyroAddress(sensor.chip);
      readConfigAddress(j, "gyro-address", sensor.where.gyroAddress);
      sensor.where.gyroDevice = j.value("gyro-device", std::string());
    }
    sensor.name = j.value("name", sensor.where.device);
    readConfigByte(j, "index", sensor.index);
    readConfigByte(j, "zone", sensor.zone);
    readConfigByte(j, "subzone", sensor.subzone);
    readConfigValue(j, "temperature-correction", sensor.temperatureCorrection);
    readConfigMeasurements(j, sensor.meas);

    // A configured sensor is used even if it does not answer now (it may get
    // power later). It is set up again before each reading until it answers;
    // with "chip" : "auto" the chip id is read then.
    std::string errmsg;
    sensor.psensor = CImu::create(sensor.where, sensor.chip, m_spiSpeed, errmsg);
    if (NULL == sensor.psensor) {
      if (IMU_NO_ANSWER != errmsg) {
        spdlog::error("[vscpl2drv-rpi-bmi160] Sensor '{}' ({}): {}", sensor.name, where(sensor), errmsg);
        continue;
      }
      spdlog::warn("[vscpl2drv-rpi-bmi160] Sensor '{}' ({}) {}. It is tried again at each reading.",
                   sensor.name,
                   where(sensor),
                   errmsg);
    }
    else if (!sensor.psensor->init(m_settings, errmsg)) {
      spdlog::warn("[vscpl2drv-rpi-bmi160] Sensor '{}' ({}): the {} {}. It is tried again at each reading.",
                   sensor.name,
                   where(sensor),
                   sensor.psensor->chipName(),
                   errmsg);
    }

    if (0 != sensor.where.device.rfind(IMU_SPIDEV, 0)) {
      used.insert(sensor.where.device + "@" + std::to_string(sensor.where.address));
      if (CImu::hasGyroBus()) {
        used.insert(sensor.where.device + "@" + std::to_string(sensor.where.gyroAddress));
      }
    }
    indexes.insert(sensor.index);
    m_sensors.push_back(sensor);
    spdlog::info("[vscpl2drv-rpi-bmi160] Sensor '{}' ({}) on {}: index {}, zone {}, subzone {}.",
                 sensor.name,
                 ((NULL != sensor.psensor) && sensor.psensor->isInitialized()) ? sensor.psensor->chipName()
                                                                               : "not answering",
                 where(sensor),
                 sensor.index,
                 sensor.zone,
                 sensor.subzone);
  }

  if (m_bAutodetect) {

    // The buses to look at: the configured list, or all I2C buses
    std::vector<std::string> candidates = m_autodetectDevices;
    if (candidates.empty()) {
      candidates = CI2c::listBuses();
    }

    // The chip id at each address tells if it is one of the chips, and which.
    // SPI devices are not looked at: an SPI device does not tell what is
    // connected to it.
    const std::vector<std::pair<uint8_t, uint8_t>> addresses = CImu::autodetectAddresses();
    for (const std::string &dev : candidates) {
      if (0 == dev.rfind(IMU_SPIDEV, 0)) {
        spdlog::warn("[vscpl2drv-rpi-bmi160] Autodetect: {} is an SPI device; configure it in 'sensors'.", dev);
        continue;
      }
      for (const auto &pair : addresses) {
        imu_where_t w;
        w.device      = dev;
        w.address     = pair.first;
        w.gyroAddress = pair.second;
        if (used.count(dev + "@" + std::to_string(w.address)) ||
            (CImu::hasGyroBus() && used.count(dev + "@" + std::to_string(w.gyroAddress)))) {
          continue;
        }
        std::string errmsg;
        CImu *psensor = CImu::create(w, IMU_CHIP_AUTO, m_spiSpeed, errmsg);
        if (NULL == psensor) {
          spdlog::debug("[vscpl2drv-rpi-bmi160] Autodetect: {} {}.", describeWhere(w), errmsg);
          continue;
        }
        if (!psensor->init(m_settings, errmsg)) {
          spdlog::warn("[vscpl2drv-rpi-bmi160] Autodetect: the {} on {} {}.",
                       psensor->chipName(),
                       describeWhere(w),
                       errmsg);
          delete psensor;
          continue;
        }

        sensor_t sensor;
        initSensor(sensor);
        sensor.where = w;
        sensor.chip  = psensor->getChip();
        sensor.name  = fmt::format("{}@0x{:02X}", dev, w.address);
        if (CImu::hasGyroBus()) {
          used.insert(dev + "@" + std::to_string(w.address));
          used.insert(dev + "@" + std::to_string(w.gyroAddress));
        }
        // Each sensor found gets the first free index from 'index' in steps
        // of eight, so its measurements (indexes 0-6) do not overlap others
        int index = m_index;
        while (indexes.count(static_cast<uint8_t>(index)) && (index + 8 <= 255)) {
          index += 8;
        }
        sensor.index         = static_cast<uint8_t>(index);
        sensor.bAutodetected = true;
        sensor.psensor       = psensor;
        indexes.insert(sensor.index);
        m_sensors.push_back(sensor);
        spdlog::info("[vscpl2drv-rpi-bmi160] Found a {} on {}: index {}, zone {}, subzone {}.",
                     psensor->chipName(),
                     describeWhere(w),
                     sensor.index,
                     sensor.zone,
                     sensor.subzone);
      }
    }
  }

  return m_sensors.size();
}

///////////////////////////////////////////////////////////////////////////////
// closeSensors
//

void
CBmi160Drv::closeSensors(void)
{
  for (sensor_t &sensor : m_sensors) {
    delete sensor.psensor; // Stops the measurements
    sensor.psensor = NULL;
  }
  m_sensors.clear();
}

///////////////////////////////////////////////////////////////////////////////
// workerStarted
//

void
CBmi160Drv::workerStarted(void)
{
  // The first reading right away
  m_nextRead = std::chrono::steady_clock::now();
}

///////////////////////////////////////////////////////////////////////////////
// handleHostEvent
//

void
CBmi160Drv::handleHostEvent(const vscpEvent * /*pEvent*/)
{
  // The driver only sends events
}

///////////////////////////////////////////////////////////////////////////////
// poll
//

void
CBmi160Drv::poll(void)
{
  auto now = std::chrono::steady_clock::now();
  if (now >= m_nextRead) {
    m_nextRead += std::chrono::microseconds(static_cast<int64_t>(m_interval * 1e6));
    if (m_nextRead < now) {
      m_nextRead = now + std::chrono::microseconds(static_cast<int64_t>(m_interval * 1e6));
    }
    for (sensor_t &sensor : m_sensors) {
      sensor.bDue = true;
    }
  }

  // The samples of each sensor are read one by one, as the chip makes them
  for (sensor_t &sensor : m_sensors) {
    if (sensor.bDue && (now >= sensor.readyAt)) {
      readSensor(sensor);
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// readSensor
//

void
CBmi160Drv::readSensor(sensor_t &sensor)
{
  auto now = std::chrono::steady_clock::now();
  std::string errmsg;

  auto lost = [&](void) {
    sensor.bDue       = false;
    sensor.bMeasuring = false;
    sensor.samples    = 0;
    if (NULL != sensor.psensor) {
      sensor.psensor->setUninitialized(); // Set up again at the next reading
    }
    if (!sensor.bLostReported) {
      spdlog::error("[vscpl2drv-rpi-bmi160] Sensor '{}' ({}) does not answer{}.",
                    sensor.name,
                    describeWhere(sensor.where),
                    (errmsg.empty() || (IMU_NO_ANSWER == errmsg)) ? "" : ": " + errmsg);
      sensor.bLostReported = true;
      if (m_bReportErrors) {
        sendSensorError(sensor, VSCP_TYPE_ERROR_HARDWARE);
      }
    }
  };

  // A sensor that has not answered, or has been lost, is set up again
  // (reset and settings). Its first sample is read when it has measured.
  if (NULL == sensor.psensor) {
    sensor.psensor = CImu::create(sensor.where, sensor.chip, m_spiSpeed, errmsg);
    if (NULL == sensor.psensor) {
      lost();
      return;
    }
  }
  if (!sensor.psensor->isInitialized()) {
    if (!sensor.psensor->init(m_settings, errmsg)) {
      lost();
      return;
    }
    sensor.readyAt = now + std::chrono::milliseconds(BMI160DRV_START_MS);
    return;
  }

  imu_data_t data;
  if (!sensor.psensor->readData(data)) {
    lost();
    return;
  }
  if (!sensor.bMeasuring) {
    sensor.bMeasuring = true;
    sensor.samples    = 0;
    for (double &s : sensor.sum) {
      s = 0;
    }
  }
  sensor.sum[0] += data.ax;
  sensor.sum[1] += data.ay;
  sensor.sum[2] += data.az;
  sensor.sum[3] += data.gx;
  sensor.sum[4] += data.gy;
  sensor.sum[5] += data.gz;
  sensor.samples++;
  sensor.last = data;
  if (sensor.samples < m_average) {
    // The next sample when the chip has made it
    sensor.readyAt = now + std::chrono::milliseconds(BMI160DRV_SAMPLE_MS);
    return;
  }

  sensor.bDue       = false;
  sensor.bMeasuring = false;
  if (sensor.bLostReported) {
    spdlog::info("[vscpl2drv-rpi-bmi160] Sensor '{}' answers again.", sensor.name);
    sensor.bLostReported = false;
  }

  imu_data_t reading = sensor.last;
  reading.ax         = sensor.sum[0] / sensor.samples;
  reading.ay         = sensor.sum[1] / sensor.samples;
  reading.az         = sensor.sum[2] / sensor.samples;
  reading.gx         = sensor.sum[3] / sensor.samples;
  reading.gy         = sensor.sum[4] / sensor.samples;
  reading.gz         = sensor.sum[5] / sensor.samples;
  sensor.samples     = 0;
  sendReading(sensor, reading);
}

///////////////////////////////////////////////////////////////////////////////
// sendReading
//

void
CBmi160Drv::sendReading(sensor_t &sensor, const imu_data_t &data)
{
  auto send = [&](measurementId id, double value) {
    if (!sensor.meas[id].bEnable) {
      return;
    }
    vscpEventEx ex;
    if (!makeMeasurementEvent(ex, sensor, id, value)) {
      spdlog::error("[vscpl2drv-rpi-bmi160] Failed to make the {} event of sensor '{}'.",
                    g_measurements[id].name,
                    sensor.name);
      return;
    }
    if (VSCP_ERROR_SUCCESS != addEvent2ReceiveQueue(ex)) {
      spdlog::warn("[vscpl2drv-rpi-bmi160] The {} of sensor '{}' was dropped (queue full).",
                   g_measurements[id].name,
                   sensor.name);
    }
  };

  send(MEAS_ACCEL_X, data.ax);
  send(MEAS_ACCEL_Y, data.ay);
  send(MEAS_ACCEL_Z, data.az);
  send(MEAS_RATE_X, data.gx);
  send(MEAS_RATE_Y, data.gy);
  send(MEAS_RATE_Z, data.gz);

  double pitch = 0, roll = 0, tilt = 0;
  bool bAngles = angles(data.ax, data.ay, data.az, pitch, roll, tilt);
  if (bAngles) {
    send(MEAS_PITCH, pitch);
    send(MEAS_ROLL, roll);
    send(MEAS_TILT, tilt);
  }

  // The temperature correction is for the chip heating itself (and its
  // surroundings): the reported temperature is lowered by it.
  double temperature = data.temperature - sensor.temperatureCorrection;
  if (data.bTemperature) {
    send(MEAS_TEMPERATURE, temperature);
  }

  if (m_bDebug) {
    spdlog::debug(
      "[vscpl2drv-rpi-bmi160] Sensor '{}': {:.3f}, {:.3f}, {:.3f} m/s², {:.2f}, {:.2f}, {:.2f} °/s, {}, {}.",
      sensor.name,
      data.ax,
      data.ay,
      data.az,
      data.gx,
      data.gy,
      data.gz,
      bAngles ? fmt::format("pitch {:.1f}°, roll {:.1f}°, tilt {:.1f}°",
                            pitch * 180 / M_PI,
                            roll * 180 / M_PI,
                            tilt * 180 / M_PI)
              : std::string("no angles (no gravity)"),
      data.bTemperature ? fmt::format("{:.1f} °C", temperature) : std::string("no temperature"));
  }
}

///////////////////////////////////////////////////////////////////////////////
// angles
//
// With the chip still, it measures only the gravity, 1 g upwards (a chip
// flat on a table reads +1 g on z). Pitch and roll are the usual ones of
// an accelerometer (as in Freescale AN3461, with roll about x first):
// pitch is +90° with the x axis pointing down, roll +90° with the y axis
// pointing up.
//

bool
CBmi160Drv::angles(double x, double y, double z, double &pitch, double &roll, double &tilt)
{
  double g = sqrt(x * x + y * y + z * z);
  if (g < BMI160DRV_MIN_ANGLE_G * IMU_G) {
    pitch = roll = tilt = 0;
    return false;
  }
  // + 0.0 turns -0 (atan2 of -0, from x = 0) into 0, so a flat chip does not
  // report "-0"
  pitch    = atan2(-x, sqrt(y * y + z * z)) + 0.0;
  roll     = atan2(y, z) + 0.0;
  double c = z / g;
  tilt     = acos((c > 1) ? 1 : ((c < -1) ? -1 : c));
  return true;
}

// Store a value MSB first
static void
putBigEndian(uint8_t *p, const void *pvalue, size_t size)
{
  const uint8_t *v = static_cast<const uint8_t *>(pvalue);
  for (size_t i = 0; i < size; i++) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    p[i] = v[size - 1 - i];
#else
    p[i] = v[i];
#endif
  }
}

// The normalized integer coding of a value: the data coding byte, the
// exponent byte (bit 7 set: the decimal point is moved left by bits 0-4)
// and a signed integer, MSB first, of at most maxBytes bytes. The value is
// given with up to seven significant digits (a float's), fewer if the
// integer does not fit. Small values, such as a field in tesla, get the
// decimals they need. vscp_convertFloatToNormalizedEventData() is not
// used: it handles only positive values.
static bool
makeNormalized(uint8_t *p, uint16_t &size, double value, uint8_t unit, uint8_t index, int maxBytes)
{
  if (!std::isfinite(value)) {
    return false;
  }
  int decimals = (0 == value) ? 0 : 6 - static_cast<int>(floor(log10(fabs(value))));
  decimals     = (decimals < 0) ? 0 : ((decimals > 31) ? 31 : decimals); // Bits 0-4 of the exponent
  for (; decimals >= 0; decimals--) {
    double scaled = round(value * pow(10.0, decimals));
    if (fabs(scaled) > 1e15) {
      continue;
    }
    int64_t n = static_cast<int64_t>(scaled);
    int d     = decimals;
    while ((d > 0) && (0 == n % 10)) {
      n /= 10;
      d--;
    }
    int bytes = 1;
    while ((bytes < 8) && ((n < -(INT64_C(1) << (8 * bytes - 1))) || (n > (INT64_C(1) << (8 * bytes - 1)) - 1))) {
      bytes++;
    }
    if (bytes > maxBytes) {
      continue;
    }
    p[0] = VSCP_DATACODING_NORMALIZED | ((unit & 3) << 3) | (index & 7);
    p[1] = d ? static_cast<uint8_t>(0x80 | d) : 0;
    for (int i = 0; i < bytes; i++) {
      p[2 + i] = static_cast<uint8_t>(static_cast<uint64_t>(n) >> (8 * (bytes - 1 - i)));
    }
    size = static_cast<uint16_t>(2 + bytes);
    return true;
  }
  return false;
}

///////////////////////////////////////////////////////////////////////////////
// makeMeasurementEvent
//

bool
CBmi160Drv::makeMeasurementEvent(vscpEventEx &ex, const sensor_t &sensor, measurementId id, double value)
{
  uint16_t type = g_measurements[id].type;

  // The temperature, the angles (computed in radian) and the angular rates
  // (in °/s) in the configured units, the acceleration in the standard unit
  // (0): m/s²
  uint8_t unit = 0;
  if ((MEAS_RATE_X == id) || (MEAS_RATE_Y == id) || (MEAS_RATE_Z == id)) {
    unit  = static_cast<uint8_t>(m_rateUnit);
    value = (UNIT_RPM == m_rateUnit) ? value / 6.0 : value / 360.0;
  }
  if ((MEAS_PITCH == id) || (MEAS_ROLL == id) || (MEAS_TILT == id)) {
    unit = static_cast<uint8_t>(m_angleUnit);
    if (UNIT_DEGREE == m_angleUnit) {
      value = value * 180.0 / M_PI;
    }
  }
  if (MEAS_TEMPERATURE == id) {
    unit = static_cast<uint8_t>(m_temperatureUnit);
    if (UNIT_KELVIN == m_temperatureUnit) {
      value += 273.15;
    }
    else if (UNIT_FAHRENHEIT == m_temperatureUnit) {
      value = value * 9.0 / 5.0 + 32.0;
    }
  }

  uint8_t index = static_cast<uint8_t>(sensor.index + sensor.meas[id].index);

  memset(&ex, 0, sizeof(ex));
  ex.head       = VSCP_PRIORITY_NORMAL;
  ex.vscp_class = m_vscpClass;
  ex.vscp_type  = type;
  memcpy(ex.GUID, m_guid.getGUID(), 16);
  if (sensor.meas[id].guidId >= 0) {
    // The measurement has its own GUID: the two last bytes are its id
    ex.GUID[14] = static_cast<uint8_t>((sensor.meas[id].guidId >> 8) & 0xFF);
    ex.GUID[15] = static_cast<uint8_t>(sensor.meas[id].guidId & 0xFF);
  }
  vscp_setEventExToNow(&ex);

  switch (m_vscpClass) {

    case VSCP_CLASS1_MEASUREMENT: {
      // Sensor index 0-7 in the data coding byte
      uint8_t idx = index & 7;
      if (measurementCoding::STRING == m_coding) {
        return vscp_makeStringMeasurementEventEx(&ex, value, unit, idx);
      }
      if (measurementCoding::NORMALIZED == m_coding) {
        // Data coding, exponent and up to six bytes
        uint16_t size = 0;
        if (!makeNormalized(ex.data, size, value, unit, idx, 6)) {
          return false;
        }
        ex.sizeData = size;
        return true;
      }
      return vscp_makeFloatMeasurementEventEx(&ex, static_cast<float>(value), unit, idx);
    }

    case VSCP_CLASS1_MEASUREMENT64: {
      putBigEndian(ex.data, &value, 8);
      ex.sizeData = 8;
      return true;
    }

    case VSCP_CLASS1_MEASUREMENT32: {
      float f = static_cast<float>(value);
      putBigEndian(ex.data, &f, 4);
      ex.sizeData = 4;
      return true;
    }

    case VSCP_CLASS1_MEASUREZONE: {
      // Index, zone, subzone, then a normalized integer (data coding,
      // exponent and up to three bytes)
      uint16_t size = 0;
      if (!makeNormalized(ex.data + 3, size, value, unit, 0, 3)) {
        return false;
      }
      ex.data[0]  = index;
      ex.data[1]  = sensor.zone;
      ex.data[2]  = sensor.subzone;
      ex.sizeData = 3 + size;
      return true;
    }

    case VSCP_CLASS2_MEASUREMENT_STR:
      return vscp_makeLevel2StringMeasurementEventEx(&ex, type, value, unit, index, sensor.zone, sensor.subzone);

    case VSCP_CLASS2_MEASUREMENT_FLOAT:
      return vscp_makeLevel2FloatMeasurementEventEx(&ex, type, value, unit, index, sensor.zone, sensor.subzone);
  }

  return false;
}

///////////////////////////////////////////////////////////////////////////////
// sendSensorError
//

void
CBmi160Drv::sendSensorError(const sensor_t &sensor, uint16_t type)
{
  vscpEventEx ex;
  memset(&ex, 0, sizeof(ex));
  ex.head       = VSCP_PRIORITY_NORMAL;
  ex.vscp_class = VSCP_CLASS1_ERROR;
  ex.vscp_type  = type;
  memcpy(ex.GUID, m_guid.getGUID(), 16);
  ex.sizeData = 3;
  ex.data[0]  = sensor.index;
  ex.data[1]  = sensor.zone;
  ex.data[2]  = sensor.subzone;
  vscp_setEventExToNow(&ex);
  addEvent2ReceiveQueue(ex);
}

///////////////////////////////////////////////////////////////////////////////
//                           Worker thread
///////////////////////////////////////////////////////////////////////////////

//
// The worker thread reads the sensors at the configured interval (poll) and
// drops the events from the host: the driver acts on none of them.
//

void *
workerThread(void *pData)
{
  CBmi160Drv *pDrv = (CBmi160Drv *) pData;
  if (NULL == pDrv) {
    spdlog::error("[vscpl2drv-rpi-bmi160] workerThread: Invalid CBmi160Drv pointer.");
    return NULL;
  }

  spdlog::info("[vscpl2drv-rpi-bmi160] Worker thread started.");

  pDrv->workerStarted();

  while (!pDrv->m_bQuit) {

    //--------------------------------------------------------------------
    // Wait (max 100 ms) for an event from the host to send to the device
    //--------------------------------------------------------------------

    bool bEventAvailable = false;

    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) == -1) {
      continue;
    }
    ts.tv_nsec += 50 * 1000000L; // 50 ms
    if (ts.tv_nsec >= 1000000000) {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000;
    }
    if (sem_timedwait(&pDrv->m_semSendQueue, &ts) == 0) {
      bEventAvailable = true;
    }

    if (bEventAvailable && !pDrv->m_bQuit) {

      // Get the event from the send queue
      vscpEvent *pEvent = NULL;
      pthread_mutex_lock(&pDrv->m_mutexSendQueue);
      if (!pDrv->m_sendQueue.empty()) {
        pEvent = pDrv->m_sendQueue.front();
        pDrv->m_sendQueue.pop_front();
      }
      pthread_mutex_unlock(&pDrv->m_mutexSendQueue);

      if (NULL == pEvent) {
        continue;
      }

      if (pDrv->m_bDebug) {
        std::string str;
        vscp_convertEventToString(str, pEvent);
        spdlog::debug("[vscpl2drv-rpi-bmi160] Event from host: {}", str);
      }

      if (vscp_doLevel2Filter(pEvent, &pDrv->m_rxfilter)) {
        pDrv->handleHostEvent(pEvent);
      }
      vscp_deleteEvent_v2(&pEvent);
    }

    // Periodic work (readings, timers, polling)
    pDrv->poll();
  }

  spdlog::info("[vscpl2drv-rpi-bmi160] Worker thread terminated.");

  return NULL;
}
