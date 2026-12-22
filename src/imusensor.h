// imusensor.h
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman, the VSCP project <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
//  The chip layer of the Bosch IMU drivers (accelerometer and gyroscope). The
//  base class, CImu, opens the bus (I2C, SPI or a simulated sensor) and
//  gives the Bosch Sensor API its bus functions. Each driver has one chip file
//  that implements the chip-specific parts with the Bosch Sensor API of its
//  chips: the chip names, ranges and addresses, init(), readData() and the
//  simulated sensor's registers.
//
//  A chip may have its gyroscope on a bus of its own (the BMI085 and BMI088
//  have one I2C address, or SPI chip select, for each). Bus 0 is the chip
//  (or its accelerometer), bus 1 its gyroscope.
//

#if !defined(VSCP_IMUSENSOR_H__INCLUDED_)
#define VSCP_IMUSENSOR_H__INCLUDED_

#include <stdint.h>

#include <string>
#include <utility>
#include <vector>

#include "i2c.h"
#include "spi.h"

// A device name that starts with this is a simulated sensor (for tests)
#define IMU_SIMULATE "simulate:"

// A device name that starts with this is an SPI device
#define IMU_SPIDEV "/dev/spidev"

// The error message of a sensor that does not answer
#define IMU_NO_ANSWER "does not answer"

// The chip is read from the chip id
#define IMU_CHIP_AUTO 0

// Standard gravity (m/s²)
#define IMU_G 9.80665

// The two buses of a chip
#define IMU_BUS_MAIN 0 // The chip, or its accelerometer
#define IMU_BUS_GYRO 1 // The gyroscope of a chip that has a bus of its own for it

///////////////////////////////////////////////////////////////////////////////
// imu_settings_t
//

struct imu_settings_t {
  int accelRange; // Accelerometer range in g (a chip that does not have it
                  // uses the next larger one, or its largest)
  int gyroRange;  // Gyroscope range in °/s: 125, 250, 500, 1000 or 2000
};

///////////////////////////////////////////////////////////////////////////////
// imu_data_t
//
// One sample
//

struct imu_data_t {
  double ax;          // Acceleration (m/s²)
  double ay;          // m/s²
  double az;          // m/s²
  double gx;          // Angular rate (°/s)
  double gy;          // °/s
  double gz;          // °/s
  bool bTemperature;  // The temperature is valid
  double temperature; // °C
};

///////////////////////////////////////////////////////////////////////////////
// imu_where_t
//
// Where a chip is
//

struct imu_where_t {
  std::string device;     // I2C bus (/dev/i2c-N), SPI device (/dev/spidevB.C) or simulated sensor
  uint8_t address;        // I2C address (not used with SPI)
  std::string gyroDevice; // The gyroscope's SPI device (a chip with a gyroscope bus of its own on SPI)
  uint8_t gyroAddress;    // The gyroscope's I2C address (a chip with a gyroscope bus of its own)
};

///////////////////////////////////////////////////////////////////////////////
// CImu
//

class CImu {

public:
  virtual ~CImu(void);

  /*!
    @brief Make the sensor object for a chip and open its bus
    @param where Where it is (bus and address, or a simulated sensor)
    @param chip The chip, or IMU_CHIP_AUTO to read the chip id (then a
      chip must answer)
    @param spiSpeed SPI clock in Hz
    @param errmsg Set to a description of the problem if it fails
    @return The sensor, or NULL
  */
  static CImu *create(const imu_where_t &where, int chip, uint32_t spiSpeed, std::string &errmsg);

  // ---- These are in the chip file of the driver ----

  /*!
    @brief The chip of a name ("auto" is IMU_CHIP_AUTO)
    @return true if the name is one of the driver's chips
  */
  static bool chipFromName(const std::string &name, int &chip);

  /*!
    @brief The name of a chip (BMI160, ...)
  */
  static const char *chipName(int chip);

  /*!
    @brief The chip names of the configuration, for messages
      ("auto or bmi160")
  */
  static const char *chipNames(void);

  /*!
    @brief The chip names, for messages ("BMI160", "BMI085 or BMI088")
  */
  static const char *chipList(void);

  /*!
    @brief Check an accelerometer range (in g)
  */
  static bool isValidAccelRange(int range);

  /*!
    @brief The accelerometer ranges, for messages ("2, 4, 8 or 16")
  */
  static const char *accelRanges(void);

  /*!
    @brief The chip's first I2C address (its accelerometer's on a chip with
      a gyroscope bus of its own)
  */
  static uint8_t defaultAddress(int chip);

  /*!
    @brief The gyroscope's first I2C address of a chip with a gyroscope bus
      of its own (0 if the gyroscope is on the chip's bus)
  */
  static uint8_t defaultGyroAddress(int chip);

  /*!
    @brief True if the driver's chips have the gyroscope on a bus of its own
  */
  static bool hasGyroBus(void);

  /*!
    @brief The I2C addresses autodetect looks at: the chip's (and the
      gyroscope's, else 0)
  */
  static std::vector<std::pair<uint8_t, uint8_t>> autodetectAddresses(void);

  /*!
    @brief Reset the chip, check its id and set it up to measure all the
      time
    @param settings How to measure
    @param errmsg Set to a description of the problem if it fails
    @return true on success
  */
  virtual bool init(const imu_settings_t &settings, std::string &errmsg) = 0;

  /*!
    @brief Read the latest sample
    @param data The sample
    @return false if the chip did not answer, or has been reset (then it
      must be set up again)
  */
  virtual bool readData(imu_data_t &data) = 0;

  // ---- In the base class ----

  /*!
    @brief Check a gyroscope range (125, 250, 500, 1000 or 2000 °/s)
  */
  static bool isValidGyroRange(int range)
  {
    return (125 == range) || (250 == range) || (500 == range) || (1000 == range) || (2000 == range);
  }

  /*!
    @brief Close the sensor
  */
  void close(void);

  /*!
    @brief Check that init() has been done
  */
  bool isInitialized(void) const { return m_bInitialized; }

  /*!
    @brief Forget the init (the chip must be set up again)
  */
  void setUninitialized(void) { m_bInitialized = false; }

  /*!
    @brief The chip
  */
  int getChip(void) const { return m_chip; }

  /*!
    @brief The chip name
  */
  const char *chipName(void) const { return chipName(m_chip); }

  /*!
    @brief Where the chip is
  */
  const imu_where_t &getWhere(void) const { return m_where; }

  /*!
    @brief True if the sensor is on an SPI bus
  */
  bool isSpi(void) const { return BUS_SPI == m_bus; }

  /*!
    @brief The accelerometer range the chip uses for a configured one (the
      configured one, the next larger one or the largest)
  */
  static int pickRange(int range, const int *ranges, int count);

protected:
  CImu(int chip);

  // ---- In the chip file ----

  /*!
    @brief A new sensor object of a chip
  */
  static CImu *newChip(int chip);

  /*!
    @brief Read the chip id of a sensor on a bus, without the Bosch API
    @param where Where it is
    @param spiSpeed SPI clock in Hz
    @param chip Set to the chip (IMU_CHIP_AUTO if it is none of the
      driver's chips)
    @param id Set to the chip id
    @param errmsg Set to a description of the problem if it fails
    @return true if the chip answered
  */
  static bool probe(const imu_where_t &where, uint32_t spiSpeed, int &chip, uint8_t &id, std::string &errmsg);

  /*!
    @brief The chip a simulated sensor is when the configuration does not
      name one
  */
  static int simDefaultChip(void);

  /*!
    @brief Simulated sensor: the registers after power on or a soft reset
  */
  virtual void simReset(void) = 0;

  /*!
    @brief Simulated sensor: fill in the data registers from the
      acceleration, angular rate and temperature it was given
    @param bus The bus that is read
  */
  virtual void simData(int bus) = 0;

  // ---- In the base class ----

  /*!
    @brief Open the buses (or set up the simulated sensor)
  */
  bool openBus(const imu_where_t &where, uint32_t spiSpeed, std::string &errmsg);

  /*!
    @brief Read registers. On SPI the register address has the read bit set
      and the first byte of the answer is not returned (the Bosch APIs ask
      for the dummy bytes themselves).
    @return 0 on success, -1 if it fails
  */
  int8_t busRead(int bus, uint8_t reg, uint8_t *pdata, uint32_t len);

  /*!
    @brief Write consecutive registers from reg
    @return 0 on success, -1 if it fails
  */
  int8_t busWrite(int bus, uint8_t reg, const uint8_t *pdata, uint32_t len);

  /*!
    @brief Wait (not with the simulated sensor, which is never busy)
  */
  void busDelayUs(uint32_t period);

  /*!
    @brief Simulated sensor: a read. The default fills in the data
      registers and copies the registers from reg.
  */
  virtual void simRead(int bus, uint8_t reg, uint8_t *pdata, uint32_t len);

  /*!
    @brief Simulated sensor: a write. The default writes the registers one by
      one from reg with simWriteReg().
  */
  virtual void simWrite(int bus, uint8_t reg, const uint8_t *pdata, uint32_t len);

  /*!
    @brief Simulated sensor: a register was written (the default stores it)
  */
  virtual void simWriteReg(int bus, uint8_t reg, uint8_t value) { m_simRegs[bus & 1][reg] = value; }

  /*!
    @brief Simulated sensor: false for a register that a burst write does
      not step past (a data port)
  */
  virtual bool simStepsPast(int bus, uint8_t reg) const { return (void) bus, (void) reg, true; }

  /*!
    @brief Simulated sensor: a raw value
    @param value The value (g or °/s)
    @param range The range (g or °/s): full scale
    @param bits Bits of the value (12 or 16)
    @return The value, clamped to the range
  */
  static int32_t simCounts(double value, double range, int bits);

  /*!
    @brief Simulated sensor: put a 16-bit value in two registers (LSB first)
  */
  void simPut16(int bus, uint8_t reg, int32_t value);

  enum busType { BUS_I2C, BUS_SPI, BUS_SIM };

  int m_chip;                // The chip
  imu_where_t m_where;       // Where it is
  busType m_bus;             // The kind of bus
  CI2c m_i2c[2];             // The I2C buses (the chip's, the gyroscope's)
  CSpi m_spi[2];             // The SPI devices
  bool m_bOpen;              // True when open
  bool m_bInitialized;       // True when set up for measurements
  imu_settings_t m_settings; // Settings of the last init

  // Simulated sensor
  bool m_bSimPresent;        // It answers
  double m_simAccel[3];      // Acceleration (g)
  double m_simGyro[3];       // Angular rate (°/s)
  double m_simTemperature;   // °C
  uint8_t m_simRegs[2][256]; // The registers of each bus

  friend class CImuTest;
};

#endif
