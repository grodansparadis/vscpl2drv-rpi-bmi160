# vscpl2drv-rpi-bmi160

<img src="images/logo_100.png" alt="VSCP logo" width="100">

**vscpl2drv-rpi-bmi160** is a VSCP Level II driver that reads Bosch BMI160 IMUs (accelerometer and gyroscope) on the I²C or SPI bus and sends the acceleration, the angular rate, the pitch, roll and tilt of the chip and its temperature as VSCP measurement events.

* Raspberry Pi with 32-bit (armhf) or 64-bit (arm64) Raspberry Pi OS, and any other Linux computer with I²C or SPI.
* Uses the kernel's i2c-dev and spidev interfaces: no wiringPi, pigpio or other library, and no root rights.
* Finds the sensors by itself, at addresses 0x68 and 0x69 on every I²C bus, and checks the chip id. SPI sensors are listed in the configuration.
* Ten measurements from each reading, each with its own sensor index, and its own GUID if you want: acceleration x, y and z, angular rate x, y and z, pitch, roll and tilt, and the chip temperature.
* Accelerometer range ±2 to ±16 g, gyroscope range ±125 to ±2000 °/s, and an average of up to 50 samples in each reading.
* Reports at the interval you set.
* Any measurement class: CLASS1.MEASUREMENT (float, string or normalized integer), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR.
* A sensor that stops answering is reported with CLASS1.ERROR.

The driver is loaded by the [VSCP daemon](https://github.com/grodansparadis/vscp), [VSCP Works](https://github.com/grodansparadis/vscp-works-qt) or any other program that uses the [VSCP Level II driver API](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

* Driver version: ${/var/driver-name} ${/var/document-version}
* Document created: ${/var/creation-time}
* Source code: [GitHub](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160)
* Manual as PDF: [vscpl2drv-rpi-bmi160.pdf](https://github.com/grodansparadis/vscpl2drv-rpi-bmi160/releases/download/docs-latest/vscpl2drv-rpi-bmi160.pdf)

## The chip

| Chip | Chip id | I²C address | |
|------|---------|-------------|-|
| BMI160 | 0xD1 | 0x68 or 0x69 | Used on very many boards. Bosch no longer lists it among its products. |

It has a 16-bit accelerometer (±2 to ±16 g), a 16-bit gyroscope (±125 to ±2000 °/s) and a temperature sensor, and is read over I²C or SPI. The driver reads it with Bosch Sensortec's [BMI160 Sensor API](https://github.com/boschsensortec/BMI160_SensorAPI), Bosch's own driver. Boards with the chip, a regulator and pull-up resistors are made by Bosch (shuttle boards), Adafruit, SparkFun, DFRobot, Seeed and others.

[filename](./bottom-copyright.md ':include')
