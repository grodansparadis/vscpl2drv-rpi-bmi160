# vscpl2drv-rpi-bmi160

![License](https://img.shields.io/badge/license-MIT-blue.svg)
[![Linux](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/actions/workflows/build-linux.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/actions/workflows/build-linux.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi arm64](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/actions/workflows/build-raspberry-pi-arm64.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/actions/workflows/build-raspberry-pi-arm64.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi armhf](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/actions/workflows/build-raspberry-pi-armhf.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/actions/workflows/build-raspberry-pi-armhf.yml?query=branch%3Amain+is%3Asuccess)
[![Project Status: Active](https://www.repostatus.org/badges/latest/active.svg)](https://www.repostatus.org/#active)

<img src="./logo.png" width="100">

**Documentation:** <https://grodansparadis.github.io/vscpl2drv-rpi-bmi160/>

  * **Available for**: Linux (Raspberry Pi 32-bit and 64-bit, and other Linux computers with I²C or SPI)
  * **Driver**: libvscpl2drv-rpi-bmi160.so

## Introduction

A VSCP Level II driver that reads Bosch BMI160 IMUs (accelerometer and gyroscope) on the I²C or SPI bus and sends their readings as VSCP measurement events.

* **Ten measurements**: acceleration along x, y and z (m/s²), angular rate about x, y and z (rpm, or revolutions per second), the pitch, roll and tilt of the chip from the gravity (degree or radian), and the chip temperature. Each has its own sensor index and, if you want, its own GUID.
* **Bosch's code**: the chip is read with Bosch Sensortec's own [BMI160 Sensor API](https://github.com/boschsensortec/BMI160_SensorAPI).
* **I²C or SPI**: addresses 0x68 and 0x69 on every `/dev/i2c-*` bus are looked at; sensors on `/dev/spidevB.C`, or with their own settings, are listed in the configuration.
* **Settings**: accelerometer range (±2 to ±16 g), gyroscope range (±125 to ±2000 °/s) and an average of up to 50 samples for each reading.
* **Any measurement class**: CLASS1.MEASUREMENT (float, string or normalized), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR; temperature in °C, K or °F.
* **Errors**: a sensor that stops answering, or is reset, is reported with CLASS1.ERROR, and set up again when it answers.
* **No libraries**: the kernel's i2c-dev and spidev interfaces are used directly (no wiringPi or pigpio), and no root rights are needed, only the `i2c` or `spi` group.
* `"device" : "simulate:0,0,1,0,0,30"` gives a sensor in memory with the chip's registers, to try the driver without hardware.

VSCP has no measurement type for angular velocity, so the angular rate is sent as a [frequency](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement?id=type9), in revolutions per minute (unit 3) or per second (Hz, unit 0): 1 rpm is 6 °/s.

The driver reports readings at an interval: it does not fuse the readings into an orientation, and does not use the chip's features (step counter, gestures and so on).

The driver has been tested with simulated sensors only, not yet with a real BMI160.

## Documentation

The manual is at <https://grodansparadis.github.io/vscpl2drv-rpi-bmi160> and [as a PDF](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/releases/download/docs-latest/vscpl2drv-rpi-bmi160.pdf). The sources are in the [docs](./docs) folder.

## Install

Install with apt from the VSCP apt repository, <https://apt.vscp.org> (see [Install the driver](https://grodansparadis.github.io/vscpl2drv-rpi-bmi160/#/./install)), or download the Debian package for your computer (arm64 for 64-bit Raspberry Pi OS, armhf for 32-bit, amd64 for a PC) from the [releases](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/releases) and install it with `sudo apt install ./vscpl2drv-rpi-bmi160_x.y.z_arm64.deb`. Turn on I²C (or SPI) with `raspi-config`.

## Build

```bash
sudo apt install build-essential cmake libssl-dev libexpat1-dev pandoc
./build-unix.sh
```

Everything else (the VSCP code, spdlog, nlohmann/json and Bosch's BMI160 Sensor API) is fetched by CMake. `ctest --test-dir build` runs the tests. See [docs/build.md](./docs/build.md), which also shows how to cross-compile for the Raspberry Pi.

## Other sources of information

 * The VSCP site - https://www.vscp.org
 * The VSCP document site - https://docs.vscp.org/
 * VSCP discussions - https://github.com/grodansparadis/vscp/discussions

## License

The driver code is released under the [MIT license](./LICENSE). The documentation is licensed under Creative Commons BY 4.0.

The driver includes Bosch Sensortec's BMI160 Sensor API (bmi160.c), which is licensed under BSD-3-Clause; its license is installed with the driver (*share/doc/vscpl2drv-rpi-bmi160/LICENSE.BMI160_SensorAPI*).
