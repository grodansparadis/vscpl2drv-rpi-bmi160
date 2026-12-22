// spi.cpp:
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

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <linux/spi/spidev.h>

#include "spi.h"

///////////////////////////////////////////////////////////////////////////////
// Constructor
//

CSpi::CSpi(void)
{
  m_speed = 1000000;
  m_fd    = -1;
}

///////////////////////////////////////////////////////////////////////////////
// Destructor
//

CSpi::~CSpi(void)
{
  close();
}

///////////////////////////////////////////////////////////////////////////////
// open
//

bool
CSpi::open(const std::string &device, uint32_t speed, uint8_t mode, std::string &errmsg)
{
  close();
  m_device = device;
  m_speed  = speed;

  m_fd = ::open(device.c_str(), O_RDWR);
  if (m_fd < 0) {
    errmsg = "Failed to open " + device + ": " + strerror(errno);
    if (EACCES == errno) {
      errmsg += " (add the user to the group that owns the device, normally spi)";
    }
    return false;
  }

  uint8_t bits = 8;
  if ((ioctl(m_fd, SPI_IOC_WR_MODE, &mode) < 0) || (ioctl(m_fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) ||
      (ioctl(m_fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0)) {
    errmsg = "Failed to set up " + device + ": " + strerror(errno);
    ::close(m_fd);
    m_fd = -1;
    return false;
  }

  return true;
}

///////////////////////////////////////////////////////////////////////////////
// close
//

void
CSpi::close(void)
{
  if (m_fd >= 0) {
    ::close(m_fd);
  }
  m_fd = -1;
}

///////////////////////////////////////////////////////////////////////////////
// transfer
//

bool
CSpi::transfer(const uint8_t *ptx, uint8_t *prx, size_t len)
{
  if (m_fd < 0) {
    return false;
  }

  struct spi_ioc_transfer tr;
  memset(&tr, 0, sizeof(tr));
  tr.tx_buf        = reinterpret_cast<uintptr_t>(ptx);
  tr.rx_buf        = reinterpret_cast<uintptr_t>(prx);
  tr.len           = static_cast<uint32_t>(len);
  tr.speed_hz      = m_speed;
  tr.bits_per_word = 8;

  return ioctl(m_fd, SPI_IOC_MESSAGE(1), &tr) >= 1;
}
