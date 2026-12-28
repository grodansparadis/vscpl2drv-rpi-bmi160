# Changes in vscpl2drv-rpi-bmi160

Every change that goes into a release is listed here, newest release first.
Add each change under **Unreleased** when it is made. When a release is
tagged, rename **Unreleased** to the version and date, and start a new
**Unreleased** section above it.

## Unreleased

- Docs: link to the documentation at the top of the README
- vscp library b77097bc: VSCP event dates read from JSON and XML were one month late, and the legacy JSON key `vscpObId` is read
## v2026.12.2-alpha - 2026-12-22

First alpha: tested with simulated sensors only, not yet on a Raspberry Pi with a real sensor.

- First version of the driver: reads Bosch BMI160 IMUs on Linux I²C buses and SPI devices (Raspberry Pi 32-bit and 64-bit and other Linux computers) and sends the acceleration, angular rate, pitch, roll, tilt and chip temperature as VSCP measurement events.
- The chip is read with Bosch Sensortec's BMI160 Sensor API (the last commit of its (now archived) repository, which has fixes made after its last release, rtag_bmi160_v3.0.0), fetched by CMake (BSD-3-Clause, its license installed with the driver).
- The angular rate is sent as a frequency (VSCP has no type for angular velocity): rpm (unit 3) by default, or Hz (unit 0).
- Autodetection on all I²C buses, sensors listed in the configuration (I²C or SPI), accelerometer and gyroscope range, average of up to 50 samples, temperature correction, all measurement classes and codings, a sensor index, zone, subzone and GUID for each measurement, and CLASS1.ERROR for a sensor that stops answering or has been reset.
- Simulated sensors with the chip's registers for tests without hardware, and tests that load the driver through the Level II driver API.
- Docsify manual, man page, Debian packages and CI builds for Linux x86-64 and Raspberry Pi arm64 and armhf.
