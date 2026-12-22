// spi.h:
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
//  One device on a Linux SPI bus (/dev/spidevB.C), through the kernel's
//  spidev interface. No library and no root rights are needed, only access to
//  the device (the spi group on Raspberry Pi OS).
// ----------------------------------------------------------------------------

#if !defined(VSCP_SPI_H__INCLUDED_)
#define VSCP_SPI_H__INCLUDED_

#include <stddef.h>
#include <stdint.h>
#include <string>

///////////////////////////////////////////////////////////////////////////////
// CSpi
//

class CSpi {

public:
  CSpi(void);
  ~CSpi(void);

  /*!
    @brief Open an SPI device
    @param device The device, /dev/spidevB.C
    @param speed Clock in Hz
    @param mode SPI mode (0-3)
    @param errmsg Set to a description of the problem if the open fails
    @return true on success
  */
  bool open(const std::string &device, uint32_t speed, uint8_t mode, std::string &errmsg);

  /*!
    @brief Close the device
  */
  void close(void);

  /*!
    @brief Check if the device is open
  */
  bool isOpen(void) const { return m_fd >= 0; }

  /*!
    @brief One full duplex transfer with chip select active all the time
    @param ptx Bytes to send
    @param prx Bytes received (as many as sent)
    @param len Number of bytes
    @return true on success
  */
  bool transfer(const uint8_t *ptx, uint8_t *prx, size_t len);

  /*!
    @brief The device
  */
  const std::string &getDevice(void) const { return m_device; }

private:
  std::string m_device; // SPI device
  uint32_t m_speed;     // Clock in Hz
  int m_fd;             // spidev file descriptor
};

#endif // !defined(VSCP_SPI_H__INCLUDED_)
