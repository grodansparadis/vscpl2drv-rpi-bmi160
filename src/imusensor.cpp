// imusensor.cpp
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
//  The base class of the IMU chip layer: the bus (I2C, SPI or a simulated
//  sensor) and the parts that are the same for all chips. See imusensor.h.
//

#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include <stdlib.h>
#include <string.h>

#include "imusensor.h"

///////////////////////////////////////////////////////////////////////////////
// Constructor
//

CImu::CImu(int chip)
{
  m_chip                = chip;
  m_where.address       = 0;
  m_where.gyroAddress   = 0;
  m_bus                 = BUS_I2C;
  m_bOpen               = false;
  m_bInitialized        = false;
  m_settings.accelRange = 4;
  m_settings.gyroRange  = 2000;
  m_bSimPresent         = false;
  for (int i = 0; i < 3; i++) {
    m_simAccel[i] = 0;
    m_simGyro[i]  = 0;
  }
  m_simTemperature = 25;
  memset(m_simRegs, 0, sizeof(m_simRegs));
}

///////////////////////////////////////////////////////////////////////////////
// Destructor
//

CImu::~CImu(void)
{
  close();
}

///////////////////////////////////////////////////////////////////////////////
// pickRange
//

int
CImu::pickRange(int range, const int *ranges, int count)
{
  for (int i = 0; i < count; i++) {
    if (ranges[i] >= range) {
      return ranges[i];
    }
  }
  return ranges[count - 1];
}

///////////////////////////////////////////////////////////////////////////////
// create
//

CImu *
CImu::create(const imu_where_t &where, int chip, uint32_t spiSpeed, std::string &errmsg)
{
  // Simulated sensor:
  //   "simulate:<x g>,<y g>,<z g>,<x °/s>,<y °/s>,<z °/s>[,<°C>][,<chip>]"
  // It answers at the chip's first address (and its gyroscope at its first
  // gyroscope address). "simulate:none" is no sensor: it does not answer.
  if (0 == where.device.rfind(IMU_SIMULATE, 0)) {
    std::string what = where.device.substr(strlen(IMU_SIMULATE));
    int simChip      = (IMU_CHIP_AUTO == chip) ? simDefaultChip() : chip;
    bool bPresent    = false;
    double v[7]      = { 0, 0, 0, 0, 0, 0, 25 };

    if ("none" != what) {
      std::vector<std::string> parts;
      size_t start = 0;
      while (true) {
        size_t pos = what.find(',', start);
        parts.push_back(what.substr(start, (std::string::npos == pos) ? std::string::npos : pos - start));
        if (std::string::npos == pos) {
          break;
        }
        start = pos + 1;
      }
      int named;
      if (!parts.empty() && chipFromName(parts.back(), named) && (IMU_CHIP_AUTO != named)) {
        if ((IMU_CHIP_AUTO != chip) && (named != chip)) {
          errmsg = "is a simulated " + std::string(chipName(named)) + ", not a " + chipName(chip);
          return NULL;
        }
        simChip = named;
        parts.pop_back();
      }
      bool ok = (parts.size() >= 6) && (parts.size() <= 7);
      for (size_t i = 0; ok && (i < parts.size()); i++) {
        char *pend = NULL;
        v[i]       = strtod(parts[i].c_str(), &pend);
        ok         = !parts[i].empty() && (NULL != pend) && (0 == *pend);
      }
      for (int i = 0; ok && (i < 3); i++) {
        ok = (fabs(v[i]) <= 24) && (fabs(v[3 + i]) <= 2000);
      }
      ok = ok && (v[6] >= -40) && (v[6] <= 85);
      if (!ok) {
        errmsg = "'" + where.device +
                 "' is not a simulated sensor (simulate:<x g>,<y g>,<z g>,<x °/s>,<y °/s>,<z °/s>[,<°C>][,<chip>], "
                 "-24-24 g, -2000-2000 °/s and -40-85 °C, or simulate:none)";
        return NULL;
      }
      bPresent = (defaultAddress(simChip) == where.address) &&
                 (!hasGyroBus() || (defaultGyroAddress(simChip) == where.gyroAddress));
    }

    if ((IMU_CHIP_AUTO == chip) && !bPresent) {
      errmsg = IMU_NO_ANSWER;
      return NULL;
    }
    CImu *p = newChip(simChip);
    if (!p->openBus(where, spiSpeed, errmsg)) {
      delete p;
      return NULL;
    }
    p->m_bSimPresent = bPresent;
    for (int i = 0; i < 3; i++) {
      p->m_simAccel[i] = v[i];
      p->m_simGyro[i]  = v[3 + i];
    }
    p->m_simTemperature = v[6];
    p->simReset();
    return p;
  }

  // The chip id tells the chip
  if (IMU_CHIP_AUTO == chip) {
    uint8_t id = 0;
    if (!probe(where, spiSpeed, chip, id, errmsg)) {
      return NULL;
    }
    if (IMU_CHIP_AUTO == chip) {
      char buf[100];
      snprintf(buf, sizeof(buf), "has chip id 0x%02X: it is not a ", id);
      errmsg = std::string(buf) + chipList();
      return NULL;
    }
  }

  CImu *p = newChip(chip);
  if (!p->openBus(where, spiSpeed, errmsg)) {
    delete p;
    return NULL;
  }
  return p;
}

///////////////////////////////////////////////////////////////////////////////
// openBus
//

bool
CImu::openBus(const imu_where_t &where, uint32_t spiSpeed, std::string &errmsg)
{
  close();
  m_where        = where;
  m_bInitialized = false;

  if (0 == where.device.rfind(IMU_SIMULATE, 0)) {
    m_bus   = BUS_SIM;
    m_bOpen = true;
    return true;
  }

  if (0 == where.device.rfind(IMU_SPIDEV, 0)) {
    m_bus = BUS_SPI;
    // SPI mode 0 (the chips also take mode 3)
    if (!m_spi[IMU_BUS_MAIN].open(where.device, spiSpeed, 0, errmsg)) {
      return false;
    }
    if (hasGyroBus()) {
      if (where.gyroDevice.empty()) {
        errmsg = "has no 'gyro-device' (the gyroscope's SPI device)";
        m_spi[IMU_BUS_MAIN].close();
        return false;
      }
      if (!m_spi[IMU_BUS_GYRO].open(where.gyroDevice, spiSpeed, 0, errmsg)) {
        m_spi[IMU_BUS_MAIN].close();
        return false;
      }
    }
    m_bOpen = true;
    return true;
  }

  m_bus = BUS_I2C;
  if (!m_i2c[IMU_BUS_MAIN].open(where.device, where.address, errmsg)) {
    return false;
  }
  if (hasGyroBus() && !m_i2c[IMU_BUS_GYRO].open(where.device, where.gyroAddress, errmsg)) {
    m_i2c[IMU_BUS_MAIN].close();
    return false;
  }
  m_bOpen = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// close
//

void
CImu::close(void)
{
  for (int i = 0; i < 2; i++) {
    m_i2c[i].close();
    m_spi[i].close();
  }
  m_bOpen        = false;
  m_bInitialized = false;
}

///////////////////////////////////////////////////////////////////////////////
// simCounts
//

int32_t
CImu::simCounts(double value, double range, int bits)
{
  int32_t full = 1 << (bits - 1);
  long c       = lround(value / range * full);
  if (c > full - 1) {
    c = full - 1;
  }
  if (c < -full) {
    c = -full;
  }
  return static_cast<int32_t>(c);
}

///////////////////////////////////////////////////////////////////////////////
// simPut16
//

void
CImu::simPut16(int bus, uint8_t reg, int32_t value)
{
  m_simRegs[bus & 1][reg]                           = static_cast<uint8_t>(value & 0xFF);
  m_simRegs[bus & 1][static_cast<uint8_t>(reg + 1)] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

///////////////////////////////////////////////////////////////////////////////
// simRead
//

void
CImu::simRead(int bus, uint8_t reg, uint8_t *pdata, uint32_t len)
{
  simData(bus);
  for (uint32_t i = 0; i < len; i++) {
    pdata[i] = m_simRegs[bus & 1][(reg + i) & 0xFF];
  }
}

///////////////////////////////////////////////////////////////////////////////
// simWrite
//

void
CImu::simWrite(int bus, uint8_t reg, const uint8_t *pdata, uint32_t len)
{
  uint8_t r = reg;
  for (uint32_t i = 0; i < len; i++) {
    simWriteReg(bus, r, pdata[i]);
    if (simStepsPast(bus, r)) {
      r++;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// busRead
//

int8_t
CImu::busRead(int bus, uint8_t reg, uint8_t *pdata, uint32_t len)
{
  bus &= 1;
  if (!m_bOpen || (0 == len)) {
    return -1;
  }
  switch (m_bus) {
    case BUS_SIM:
      if (!m_bSimPresent) {
        return -1;
      }
      simRead(bus, reg, pdata, len);
      return 0;
    case BUS_SPI: {
      std::vector<uint8_t> tx(len + 1, 0);
      std::vector<uint8_t> rx(len + 1, 0);
      tx[0]     = reg;
      CSpi &spi = m_spi[hasGyroBus() ? bus : IMU_BUS_MAIN];
      if (!spi.transfer(tx.data(), rx.data(), len + 1)) {
        return -1;
      }
      memcpy(pdata, rx.data() + 1, len);
      return 0;
    }
    default: {
      CI2c &i2c = m_i2c[hasGyroBus() ? bus : IMU_BUS_MAIN];
      return i2c.writeRead(&reg, 1, pdata, len) ? 0 : -1;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// busWrite
//

int8_t
CImu::busWrite(int bus, uint8_t reg, const uint8_t *pdata, uint32_t len)
{
  bus &= 1;
  if (!m_bOpen || (0 == len)) {
    return -1;
  }
  if (BUS_SIM == m_bus) {
    if (!m_bSimPresent) {
      return -1;
    }
    simWrite(bus, reg, pdata, len);
    return 0;
  }

  std::vector<uint8_t> buf(len + 1);
  buf[0] = reg;
  memcpy(buf.data() + 1, pdata, len);
  if (BUS_SPI == m_bus) {
    std::vector<uint8_t> rx(len + 1, 0);
    return m_spi[hasGyroBus() ? bus : IMU_BUS_MAIN].transfer(buf.data(), rx.data(), len + 1) ? 0 : -1;
  }
  return m_i2c[hasGyroBus() ? bus : IMU_BUS_MAIN].write(buf.data(), len + 1) ? 0 : -1;
}

///////////////////////////////////////////////////////////////////////////////
// busDelayUs
//

void
CImu::busDelayUs(uint32_t period)
{
  if (BUS_SIM == m_bus) {
    return; // The simulated sensor is never busy
  }
  std::this_thread::sleep_for(std::chrono::microseconds(period));
}
