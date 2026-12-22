// rpi-bmi160.h:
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
//  The main driver class of the IMU driver. It finds the chips (see
//  CImu::chipList()) on the I2C buses (or uses the configured ones, on I2C or
//  SPI), reads each at the configured interval and sends the acceleration,
//  the angular rate, the pitch, roll and tilt angles and the chip
//  temperature as VSCP measurement events.
// ----------------------------------------------------------------------------

#if !defined(VSCP_RPI_IMU_DRV_H__INCLUDED_)
#define VSCP_RPI_IMU_DRV_H__INCLUDED_

#include <chrono>
#include <list>
#include <vector>
#include <string>

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#include <semaphore.h>
#include <syslog.h>
#include <unistd.h>

#include <time.h>

#include <guid.h>
#include <vscp.h>

#include <nlohmann/json.hpp> // Needs C++11  -std=c++11

#include "spdlog/sinks/rotating_file_sink.h"
#include "spdlog/spdlog.h"

#include "imusensor.h"

// https://github.com/nlohmann/json
using json = nlohmann::json;

// Maximum number of events in the send queue
const uint16_t MAX_ITEMS_IN_QUEUE = 32000;

#define DRIVER_COPYRIGHT "Copyright © 2000-2026 Ake Hedman, the VSCP Project, https://www.vscp.org"

// Data coding of CLASS1.MEASUREMENT events
enum class measurementCoding { FLOAT, STRING, NORMALIZED };

// Least interval between readings (seconds)
#define BMI160DRV_MIN_INTERVAL 1.0

// Default SPI clock (Hz)
#define BMI160DRV_SPI_SPEED 1000000

// Time between the samples of an average (ms): the chips measure at 100 Hz
#define BMI160DRV_SAMPLE_MS 20

// Time after a chip is set up before the first sample (ms)
#define BMI160DRV_START_MS 30

// Most samples in an average
#define BMI160DRV_MAX_AVERAGE 50

// Below this acceleration (in g) the angles are not sent: the chip is in
// free fall, or the gravity is not what is measured
#define BMI160DRV_MIN_ANGLE_G 0.1

///////////////////////////////////////////////////////////////////////////////
// The measurements
//

enum measurementId {
  MEAS_ACCEL_X = 0, // m/s²
  MEAS_ACCEL_Y,     // m/s²
  MEAS_ACCEL_Z,     // m/s²
  MEAS_RATE_X,      // Angular rate about the x axis (rpm or Hz: revolutions per second)
  MEAS_RATE_Y,      // Angular rate about the y axis
  MEAS_RATE_Z,      // Angular rate about the z axis
  MEAS_PITCH,       // Rotation about the y axis, from the gravity (degree or radian)
  MEAS_ROLL,        // Rotation about the x axis, from the gravity
  MEAS_TILT,        // Angle between the z axis and the vertical
  MEAS_TEMPERATURE, // °C (or K, °F), the chip's temperature
  MEAS_COUNT
};

// Temperature unit of the temperature events
enum temperatureUnit { UNIT_KELVIN = 0, UNIT_CELSIUS = 1, UNIT_FAHRENHEIT = 2 };

// Unit of the angle events
enum angleUnit { UNIT_RADIAN = 0, UNIT_DEGREE = 1 };

// Unit of the angular rate events (units of the VSCP frequency type)
enum rateUnit { UNIT_HERTZ = 0, UNIT_RPM = 3 };

///////////////////////////////////////////////////////////////////////////////
// measurement_t
//
// How one measurement is sent
//

struct measurement_t {
  bool bEnable;   // Send it
  uint8_t index;  // Sensor index (added to the sensor's index)
  int32_t guidId; // -1: the driver GUID, else the two last GUID bytes (MSB, LSB)
};

///////////////////////////////////////////////////////////////////////////////
// sensor_t
//
// One IMU: where it is, where its events go and its state
//

struct sensor_t {
  imu_where_t where;                             // I2C bus and address, SPI device or simulated sensor
  std::string name;                              // Name in the log
  uint8_t index;                                 // Added to the measurements' sensor indexes
  uint8_t zone;                                  // Zone of its events
  uint8_t subzone;                               // Subzone of its events
  int chip;                                      // The chip (IMU_CHIP_AUTO: from the chip id)
  double temperatureCorrection;                  // Subtracted from the temperature (°C)
  measurement_t meas[MEAS_COUNT];                // The measurements
  bool bAutodetected;                            // Found by autodetection
  bool bLostReported;                            // Sensor not answering reported
  bool bDue;                                     // A reading is due
  bool bMeasuring;                               // Samples are being averaged
  int samples;                                   // Samples in the sum
  double sum[6];                                 // Sum of the samples (m/s², °/s)
  imu_data_t last;                               // The last sample
  std::chrono::steady_clock::time_point readyAt; // When the next sample is read
  CImu *psensor;                                 // The sensor (NULL until a chip of IMU_CHIP_AUTO answers)
};

///////////////////////////////////////////////////////////////////////////////
// CBmi160Drv
//
// The main driver class. The VSCP driver API (see vscpl2drv-rpi-bmi160.cpp)
// forwards all calls to an instance of this class.
//

class CBmi160Drv {

public:
  CBmi160Drv(void);
  ~CBmi160Drv(void);

  /*!
    @brief Init and start the driver
    @param path Path to configuration file (or JSON configuration string)
    @param pguid Pointer to GUID for the driver
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int open(std::string &path, const uint8_t *pguid);

  /*!
    @brief Close the driver
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int close(void);

  /*!
    @brief Load configuration from file or JSON string
    @param path Path to configuration file or a JSON configuration string
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
            VSCP_ERROR_PARSING if there is a parsing error.
  */
  int doLoadConfig(std::string &path);

  /*!
    @brief Save configuration to file
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int doSaveConfig(void);

  /*!
    @brief Start the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int start(void);

  /*!
    @brief Stop the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int stop(void);

  /*!
    @brief Restart the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int restart(void);

  /*!
    @brief Add an event to the send queue (host --> driver --> device)
    @param pEvent Pointer to the VSCP event. The driver takes over ownership
      of the event and will free it when it has been handled.
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2SendQueue(const vscpEvent *pEvent);

  /*!
    @brief Add an event to the receive queue (device --> driver --> host)
    @param pEvent Pointer to the VSCP event. The driver takes over ownership
      of the event and will free it when it has been handled.
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2ReceiveQueue(const vscpEvent *pEvent);

  /*!
    @brief Add an event ex to the receive queue (device --> driver --> host)
    @param ex Reference to the VSCP event ex
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2ReceiveQueue(vscpEventEx &ex);

  /*!
    @brief Open the configured sensors and find the others
    @return Number of sensors that are used
  */
  size_t openSensors(void);

  /*!
    @brief Close all sensors
  */
  void closeSensors(void);

  /*!
    @brief Work on a sensor: set it up if needed, read a sample, and when
      all the samples of the average are in, send the measurement events
    @param sensor The sensor
  */
  void readSensor(sensor_t &sensor);

  /*!
    @brief Send the measurement events of a reading
    @param sensor The sensor
    @param data The reading (the average acceleration and angular rate,
      and the last temperature)
  */
  void sendReading(sensor_t &sensor, const imu_data_t &data);

  /*!
    @brief The angles of the chip from the gravity it measures
    @param x Acceleration along x
    @param y Acceleration along y
    @param z Acceleration along z
    @param pitch Rotation about the y axis (radian, -π/2-π/2)
    @param roll Rotation about the x axis (radian, -π-π)
    @param tilt Angle between the z axis and the vertical (radian, 0-π)
    @return false if the acceleration is too small to give the angles
  */
  static bool angles(double x, double y, double z, double &pitch, double &roll, double &tilt);

  /*!
    @brief Make the measurement event of a value
    @param ex Event to fill in (GUID, class, type, data)
    @param sensor The sensor
    @param id Which measurement
    @param value The value
    @return true on success
  */
  bool makeMeasurementEvent(vscpEventEx &ex, const sensor_t &sensor, measurementId id, double value);

  /*!
    @brief Send CLASS1.ERROR for a sensor (sensor lost)
    @param sensor The sensor
    @param type Error type
  */
  void sendSensorError(const sensor_t &sensor, uint16_t type);

  /*!
    @brief Called by the worker thread when it starts
  */
  void workerStarted(void);

  /*!
    @brief Act on an event from the host (it has passed the rx-filter)
    @param pEvent The event
  */
  void handleHostEvent(const vscpEvent *pEvent);

  /*!
    @brief Periodic work, called by the worker thread between events
  */
  void poll(void);

public:
  /// Parsed Config file
  json m_j_config;

  // ------------------------------------------------------------------------

  // * * * Configuration

  /// Path to configuration file
  std::string m_path;

  /// True if config is remote writable
  bool m_bWriteEnable;

  /// Filters events we are not interested in
  vscpEventFilter m_rxfilter;

  /////////////////////////////////////////////////////////
  //                 Environmental sensors
  /////////////////////////////////////////////////////////

  double m_interval;                                // Seconds between readings
  uint16_t m_vscpClass;                             // Class of the measurement events
  measurementCoding m_coding;                       // Data coding (CLASS1.MEASUREMENT)
  temperatureUnit m_temperatureUnit;                // Unit of the temperature
  uint8_t m_index;                                  // Index of the sensors (added to the measurements' indexes)
  uint8_t m_zone;                                   // Zone of the sensors
  uint8_t m_subzone;                                // Subzone of the sensors
  angleUnit m_angleUnit;                            // Unit of the angles
  rateUnit m_rateUnit;                              // Unit of the angular rates
  double m_temperatureCorrection;                   // Subtracted from the temperature (°C)
  int m_average;                                    // Samples in each reading
  measurement_t m_meas[MEAS_COUNT];                 // The measurements
  imu_settings_t m_settings;                        // How the sensors measure
  uint32_t m_spiSpeed;                              // SPI clock (Hz)
  bool m_bAutodetect;                               // Look for sensors on the I2C buses
  std::vector<std::string> m_autodetectDevices;     // Buses to look at (empty: /dev/i2c-*)
  bool m_bReportErrors;                             // Send CLASS1.ERROR for lost sensors
  json m_j_sensors;                                 // Configured sensors
  std::vector<sensor_t> m_sensors;                  // The sensors in use
  std::chrono::steady_clock::time_point m_nextRead; // Time of the next reading

  /////////////////////////////////////////////////////////
  //                      Logging
  /////////////////////////////////////////////////////////

  bool m_bEnableFileLog;                       // True to enable logging
  spdlog::level::level_enum m_fileLogLevel;    // log level
  std::string m_fileLogPattern;                // log file pattern
  std::string m_path_to_log_file;              // Path to logfile
  uint32_t m_max_log_size;                     // Max size for logfile before rotating occurs
  uint16_t m_max_log_files;                    // Max log files to keep
  bool m_bConsoleLogEnable;                    // True to enable logging to console
  spdlog::level::level_enum m_consoleLogLevel; // log level
  std::string m_consoleLogPattern;             // Console log pattern

  // ------------------------------------------------------------------------

  bool m_bQuit;  // Flag to indicate that the worker thread should quit
  bool m_bDebug; // Debug flag (gives extra debug output)
  cguid m_guid;  // Driver GUID

  sem_t m_semReceiveQueue;               // Semaphore for receive queue
  pthread_mutex_t m_mutexReceiveQueue;   // Mutex for receive queue
  std::list<vscpEvent *> m_receiveQueue; // Receive queue

  sem_t m_semSendQueue;               // Semaphore for send queue
  pthread_mutex_t m_mutexSendQueue;   // Mutex for send queue
  std::list<vscpEvent *> m_sendQueue; // Send queue

  pthread_t m_workerThread; // Worker thread for the driver

private:
  uint16_t m_maxQueueSize; // Max size of send/receive queues
};

#endif // !defined(VSCP_RPI_IMU_DRV_H__INCLUDED_)
