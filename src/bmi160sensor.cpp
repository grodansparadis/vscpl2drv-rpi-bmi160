// bmi160sensor.cpp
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
//
//  The chip file of the BMI160 driver: the BMI160 with Bosch's BMI160 Sensor
//  API (github.com/boschsensortec/BMI160_SensorAPI), and its simulated
//  sensor. See imusensor.h.
//

#include <cmath>
#include <vector>

#include <stdio.h>
#include <string.h>

#include "bmi160.h"
#include "imusensor.h"

#define BMI160_CHIP 1 // The driver's only chip

#define BMI160_ADDRESS_LOW  0x68 // SDO to GND
#define BMI160_ADDRESS_HIGH 0x69 // SDO to VDDIO

#define BMI160_REG_TEMPERATURE     0x20 // Two bytes, LSB first: 23 °C + value / 512
#define BMI160_TEMPERATURE_INVALID (-32768)

// The power mode bits of PMU_STATUS that are normal mode
#define BMI160_PMU_ACC_MASK   0x30
#define BMI160_PMU_ACC_NORMAL 0x10
#define BMI160_PMU_GYR_MASK   0x0C
#define BMI160_PMU_GYR_NORMAL 0x04

static const int g_accelRanges[] = { 2, 4, 8, 16 };

// A description of a Bosch API error
static std::string
fmtError(const char *what, int8_t rslt)
{
  switch (rslt) {
    case BMI160_E_COM_FAIL:
      return IMU_NO_ANSWER;
    case BMI160_E_DEV_NOT_FOUND:
      return "is not a BMI160";
    case BMI160_E_ACCEL_ODR_BW_INVALID:
      return "refused the accelerometer's data rate and filter";
    case BMI160_E_GYRO_ODR_BW_INVALID:
      return "refused the gyroscope's data rate and filter";
    default: {
      char buf[80];
      snprintf(buf, sizeof(buf), "failed in the %s (Bosch API error %d)", what, rslt);
      return buf;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// CBmi160
//

class CBmi160 : public CImu {

public:
  CBmi160(void)
    : CImu(BMI160_CHIP)
  {
    memset(&m_dev, 0, sizeof(m_dev));
  }

  bool init(const imu_settings_t &settings, std::string &errmsg);
  bool readData(imu_data_t &data);

  /*!
    @brief Read the chip id without the Bosch API
    @return true if the chip answered
  */
  bool readChipId(uint8_t &id);

protected:
  void simReset(void);
  void simData(int bus);
  void simWriteReg(int bus, uint8_t reg, uint8_t value);

private:
  // The bus functions of the Bosch API. It gives them no pointer back to
  // the sensor, so the sensor that calls the API is set in t_current.
  static int8_t apiRead(uint8_t dev_addr, uint8_t reg, uint8_t *pdata, uint16_t len);
  static int8_t apiWrite(uint8_t dev_addr, uint8_t reg, uint8_t *pdata, uint16_t len);
  static void apiDelay(uint32_t period);

  // Sets t_current while the Bosch API is called
  class CApiScope {
  public:
    CApiScope(CBmi160 *p) { t_current = p; }
    ~CApiScope(void) { t_current = NULL; }
  };

  static thread_local CBmi160 *t_current;

  struct bmi160_dev m_dev; // The Bosch API's device
};

thread_local CBmi160 *CBmi160::t_current = NULL;

///////////////////////////////////////////////////////////////////////////////
// Chip information
//

bool
CImu::chipFromName(const std::string &name, int &chip)
{
  std::string lower;
  for (char c : name) {
    lower += static_cast<char>(tolower(static_cast<unsigned char>(c)));
  }
  if ("auto" == lower) {
    chip = IMU_CHIP_AUTO;
    return true;
  }
  if ("bmi160" == lower) {
    chip = BMI160_CHIP;
    return true;
  }
  return false;
}

const char *
CImu::chipName(int chip)
{
  return (BMI160_CHIP == chip) ? "BMI160" : "unknown chip";
}

const char *
CImu::chipNames(void)
{
  return "auto or bmi160";
}

const char *
CImu::chipList(void)
{
  return "BMI160";
}

bool
CImu::isValidAccelRange(int range)
{
  for (int r : g_accelRanges) {
    if (r == range) {
      return true;
    }
  }
  return false;
}

const char *
CImu::accelRanges(void)
{
  return "2, 4, 8 or 16";
}

uint8_t
CImu::defaultAddress(int /*chip*/)
{
  return BMI160_ADDRESS_LOW;
}

uint8_t
CImu::defaultGyroAddress(int /*chip*/)
{
  return 0;
}

bool
CImu::hasGyroBus(void)
{
  return false;
}

std::vector<std::pair<uint8_t, uint8_t>>
CImu::autodetectAddresses(void)
{
  return { { BMI160_ADDRESS_LOW, 0 }, { BMI160_ADDRESS_HIGH, 0 } };
}

CImu *
CImu::newChip(int /*chip*/)
{
  return new CBmi160();
}

int
CImu::simDefaultChip(void)
{
  return BMI160_CHIP;
}

bool
CImu::probe(const imu_where_t &where, uint32_t spiSpeed, int &chip, uint8_t &id, std::string &errmsg)
{
  CBmi160 sensor;
  chip = IMU_CHIP_AUTO;
  if (!sensor.openBus(where, spiSpeed, errmsg)) {
    return false;
  }
  if (!sensor.readChipId(id)) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if (BMI160_CHIP_ID == id) {
    chip = BMI160_CHIP;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Bus functions of the Bosch API
//

int8_t
CBmi160::apiRead(uint8_t /*dev_addr*/, uint8_t reg, uint8_t *pdata, uint16_t len)
{
  return (NULL == t_current) ? BMI160_E_COM_FAIL : t_current->busRead(IMU_BUS_MAIN, reg, pdata, len);
}

int8_t
CBmi160::apiWrite(uint8_t /*dev_addr*/, uint8_t reg, uint8_t *pdata, uint16_t len)
{
  return (NULL == t_current) ? BMI160_E_COM_FAIL : t_current->busWrite(IMU_BUS_MAIN, reg, pdata, len);
}

void
CBmi160::apiDelay(uint32_t period)
{
  if (NULL != t_current) {
    t_current->busDelayUs(period * 1000);
  }
}

///////////////////////////////////////////////////////////////////////////////
// readChipId
//

bool
CBmi160::readChipId(uint8_t &id)
{
  id = 0;
  if (isSpi()) {
    // A rising edge of the chip select puts the chip in SPI mode: a first
    // read (of the register that is there for it). The BMI160 sends no
    // dummy byte.
    uint8_t dummy = 0;
    busRead(IMU_BUS_MAIN, 0x80 | BMI160_SPI_COMM_TEST_ADDR, &dummy, 1);
    return 0 == busRead(IMU_BUS_MAIN, 0x80 | BMI160_CHIP_ID_ADDR, &id, 1);
  }
  return 0 == busRead(IMU_BUS_MAIN, BMI160_CHIP_ID_ADDR, &id, 1);
}

///////////////////////////////////////////////////////////////////////////////
// init
//

bool
CBmi160::init(const imu_settings_t &settings, std::string &errmsg)
{
  m_bInitialized = false;
  if (!m_bOpen) {
    errmsg = "is not open";
    return false;
  }

  uint8_t id = 0;
  if (!readChipId(id)) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if (BMI160_CHIP_ID != id) {
    char buf[80];
    snprintf(buf, sizeof(buf), "chip id is 0x%02X, not 0x%02X: not a BMI160", id, BMI160_CHIP_ID);
    errmsg = buf;
    return false;
  }

  CApiScope scope(this);
  memset(&m_dev, 0, sizeof(m_dev));
  m_dev.id       = m_where.address;
  m_dev.intf     = isSpi() ? BMI160_SPI_INTF : BMI160_I2C_INTF;
  m_dev.read     = apiRead;
  m_dev.write    = apiWrite;
  m_dev.delay_ms = apiDelay;

  // Checks the chip id and resets the chip
  int8_t rslt = bmi160_init(&m_dev);
  if (BMI160_OK != rslt) {
    errmsg = fmtError("init", rslt);
    return false;
  }

  // 100 Hz, normal filter, both sensors in normal mode
  int range             = pickRange(settings.accelRange, g_accelRanges, 4);
  m_dev.accel_cfg.odr   = BMI160_ACCEL_ODR_100HZ;
  m_dev.accel_cfg.bw    = BMI160_ACCEL_BW_NORMAL_AVG4;
  m_dev.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;
  m_dev.accel_cfg.range = (2 == range)   ? BMI160_ACCEL_RANGE_2G
                          : (4 == range) ? BMI160_ACCEL_RANGE_4G
                          : (8 == range) ? BMI160_ACCEL_RANGE_8G
                                         : BMI160_ACCEL_RANGE_16G;
  m_dev.gyro_cfg.odr    = BMI160_GYRO_ODR_100HZ;
  m_dev.gyro_cfg.bw     = BMI160_GYRO_BW_NORMAL_MODE;
  m_dev.gyro_cfg.power  = BMI160_GYRO_NORMAL_MODE;
  m_dev.gyro_cfg.range  = (125 == settings.gyroRange)    ? BMI160_GYRO_RANGE_125_DPS
                          : (250 == settings.gyroRange)  ? BMI160_GYRO_RANGE_250_DPS
                          : (500 == settings.gyroRange)  ? BMI160_GYRO_RANGE_500_DPS
                          : (1000 == settings.gyroRange) ? BMI160_GYRO_RANGE_1000_DPS
                                                         : BMI160_GYRO_RANGE_2000_DPS;
  rslt                  = bmi160_set_sens_conf(&m_dev);
  if (BMI160_OK != rslt) {
    errmsg = fmtError("configuration", rslt);
    return false;
  }

  m_settings            = settings;
  m_settings.accelRange = range;
  m_settings.gyroRange  = isValidGyroRange(settings.gyroRange) ? settings.gyroRange : 2000;
  m_bInitialized        = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// readData
//

bool
CBmi160::readData(imu_data_t &data)
{
  memset(&data, 0, sizeof(data));
  if (!m_bInitialized) {
    return false;
  }
  CApiScope scope(this);

  // A chip that has been reset (a power dip) is back in suspend mode, and
  // must be set up again
  uint8_t pmu = 0;
  if ((BMI160_OK != bmi160_get_regs(BMI160_PMU_STATUS_ADDR, &pmu, 1, &m_dev)) ||
      (BMI160_PMU_ACC_NORMAL != (pmu & BMI160_PMU_ACC_MASK)) ||
      (BMI160_PMU_GYR_NORMAL != (pmu & BMI160_PMU_GYR_MASK))) {
    return false;
  }

  struct bmi160_sensor_data accel;
  struct bmi160_sensor_data gyro;
  if (BMI160_OK != bmi160_get_sensor_data(BMI160_ACCEL_SEL | BMI160_GYRO_SEL, &accel, &gyro, &m_dev)) {
    return false;
  }
  double a = m_settings.accelRange * IMU_G / 32768.0;
  double g = m_settings.gyroRange / 32768.0;
  data.ax  = accel.x * a;
  data.ay  = accel.y * a;
  data.az  = accel.z * a;
  data.gx  = gyro.x * g;
  data.gy  = gyro.y * g;
  data.gz  = gyro.z * g;

  uint8_t t[2] = { 0, 0 };
  if (BMI160_OK != bmi160_get_regs(BMI160_REG_TEMPERATURE, t, 2, &m_dev)) {
    return false;
  }
  int16_t raw = static_cast<int16_t>((t[1] << 8) | t[0]);
  if (BMI160_TEMPERATURE_INVALID != raw) {
    data.bTemperature = true;
    data.temperature  = 23.0 + raw / 512.0;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Simulated sensor
//
// The registers the Bosch API and readData() use: the chip id, the error and
// power status registers, the data and temperature registers, the
// configuration registers and the command register.
//

void
CBmi160::simReset(void)
{
  uint8_t *r = m_simRegs[IMU_BUS_MAIN];
  memset(r, 0, 256);
  r[BMI160_CHIP_ID_ADDR]      = BMI160_CHIP_ID;
  r[BMI160_ACCEL_CONFIG_ADDR] = 0x28; // 100 Hz, normal filter
  r[BMI160_ACCEL_RANGE_ADDR]  = BMI160_ACCEL_RANGE_2G;
  r[BMI160_GYRO_CONFIG_ADDR]  = 0x28;
  r[BMI160_GYRO_RANGE_ADDR]   = BMI160_GYRO_RANGE_2000_DPS;
}

void
CBmi160::simWriteReg(int bus, uint8_t reg, uint8_t value)
{
  uint8_t *r = m_simRegs[bus & 1];
  if (BMI160_COMMAND_REG_ADDR == reg) {
    switch (value) {
      case BMI160_SOFT_RESET_CMD:
        simReset();
        break;
      case BMI160_ACCEL_SUSPEND_MODE:
      case BMI160_ACCEL_NORMAL_MODE:
      case BMI160_ACCEL_LOWPOWER_MODE:
        r[BMI160_PMU_STATUS_ADDR] =
          static_cast<uint8_t>((r[BMI160_PMU_STATUS_ADDR] & ~BMI160_PMU_ACC_MASK) | ((value & 0x03) << 4));
        break;
      case BMI160_GYRO_SUSPEND_MODE:
      case BMI160_GYRO_NORMAL_MODE:
      case BMI160_GYRO_FASTSTARTUP_MODE:
        r[BMI160_PMU_STATUS_ADDR] =
          static_cast<uint8_t>((r[BMI160_PMU_STATUS_ADDR] & ~BMI160_PMU_GYR_MASK) | ((value & 0x03) << 2));
        break;
      default:
        break;
    }
    return;
  }
  // The registers below 0x40 are read only, 0x7F is for the SPI mode
  if ((reg >= BMI160_ACCEL_CONFIG_ADDR) && (reg < BMI160_COMMAND_REG_ADDR)) {
    r[reg] = value;
  }
}

void
CBmi160::simData(int bus)
{
  uint8_t *r                     = m_simRegs[bus & 1];
  bool accelOn                   = (BMI160_PMU_ACC_NORMAL == (r[BMI160_PMU_STATUS_ADDR] & BMI160_PMU_ACC_MASK));
  bool gyroOn                    = (BMI160_PMU_GYR_NORMAL == (r[BMI160_PMU_STATUS_ADDR] & BMI160_PMU_GYR_MASK));
  uint8_t arange                 = r[BMI160_ACCEL_RANGE_ADDR] & 0x0F;
  int accelRange                 = (BMI160_ACCEL_RANGE_4G == arange)    ? 4
                                   : (BMI160_ACCEL_RANGE_8G == arange)  ? 8
                                   : (BMI160_ACCEL_RANGE_16G == arange) ? 16
                                                                        : 2;
  static const int gyroRanges[8] = { 2000, 1000, 500, 250, 125, 2000, 2000, 2000 };
  int gyroRange                  = gyroRanges[r[BMI160_GYRO_RANGE_ADDR] & 0x07];

  for (int i = 0; i < 3; i++) {
    simPut16(bus,
             static_cast<uint8_t>(BMI160_ACCEL_DATA_ADDR + 2 * i),
             accelOn ? simCounts(m_simAccel[i], accelRange, 16) : 0);
    simPut16(bus,
             static_cast<uint8_t>(BMI160_GYRO_DATA_ADDR + 2 * i),
             gyroOn ? simCounts(m_simGyro[i], gyroRange, 16) : 0);
  }
  r[BMI160_STATUS_ADDR] = static_cast<uint8_t>((accelOn ? 0x80 : 0) | (gyroOn ? 0x40 : 0));
  simPut16(bus,
           BMI160_REG_TEMPERATURE,
           (accelOn || gyroOn) ? static_cast<int32_t>(lround((m_simTemperature - 23.0) * 512.0))
                               : BMI160_TEMPERATURE_INVALID);
}
