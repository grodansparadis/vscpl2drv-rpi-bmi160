# FAQ

## The driver does not start: "No BMI160 found"

* Check that I²C is on: `ls /dev/i2c-*` must list devices (see [Install the driver](./install.md#turn-on-i2c)).
* Check the wiring, and that the board has power. `i2cdetect -y 1` (package i2c-tools) must show `68` or `69`.
* A sensor on SPI is not found by itself: list it in `sensors` with its `/dev/spidevB.C`.
* Run the driver with `"debug" : true` and `"console-log-level" : "debug"`: the log tells which buses were looked at.
* List the sensor in `sensors`: a listed sensor is used even if it does not answer at start.

## "Failed to open /dev/i2c-1: Permission denied"

The user that runs the driver is not in the **i2c** group (**spi** for `/dev/spidev*`):

```bash
sudo usermod -aG i2c,spi vscp
```

Then restart the daemon (or log in again).

## "Failed to select address 0x.. on /dev/i2c-1: Device or resource busy"

A kernel driver has the sensor (Linux has an IIO driver, *bmi160*), see [Install the driver](./install.md#turn-on-i2c). Remove the overlay (or the device) and reboot.

## "has chip id 0x..: it is not a BMI160"

Another chip answers at the address, such as other IMUs and real-time clocks (InvenSense's MPU-6050 and MPU-9250, the DS1307 and DS3231 clocks, and Bosch's BMI270 and BMI323, read with their own drivers). Check with `i2cdetect` what is on the bus, and the `address` in `sensors`. Autodetection leaves such chips alone (the log has them at the debug level).

## Why is the angular rate in rpm?

VSCP has no measurement type for angular velocity, so the driver sends it as a frequency, which VSCP has: revolutions per minute (unit 3) by default, or revolutions per second (Hz, unit 0) with `"angular-rate-unit" : "Hz"`. In °/s it is rpm × 6, or Hz × 360.

## The angular rate is not 0 when the sensor is still

A gyroscope has a small offset, some tenths of a °/s, that changes with the temperature. Subtract the reading when the sensor is still, or use `average` to see it.

## The angles move when the sensor is moved

They are worked out from the gravity, and when the sensor is sped up, slowed down or shaken, that acceleration is added to the gravity. Use `average` to smooth out vibration. The angles are right when the sensor is still. The driver does not fuse the gyroscope into them: for an orientation that follows fast moves, fuse the readings yourself, or use a sensor that does it, such as Bosch's BNO055 or BHI260AP.

## Why is there no heading?

An accelerometer measures the gravity, which points the same way however the sensor is turned about the vertical, and a gyroscope only tells how fast it turns: neither can tell the heading. That takes a magnetometer, such as the BMM150 or BMM350.

## The temperature is too high

The temperature is that of the chip, warmed by the board and anything near it: it is there to tell the chip's own drift. Set `temperature-correction` to the difference from a good thermometer next to it.

## Which ranges should I use?

The smallest that are never reached. A sensor that is only tilted, or moves slowly, never sees much more than 1 g and turns slowly: ±2 g (±3 g on a BMI088) and ±125 or ±250 °/s give the finest steps. Knocks and vibration on machines need ±8 or ±16 g, and fast turns ±1000 or ±2000 °/s. A reading beyond the range shows as the end of the range.

## Can I use two sensors on one bus?

Yes: one at 0x68 and one at 0x69. More sensors need more I²C buses, or SPI (one sensor per chip select). Each sensor found gets its own sensor indexes (0-6, 8-14, ...). CLASS1.MEASUREMENT has room for one sensor only: with more, use a class with room for more sensor indexes, see [Finding the sensors](./configure.md#finding-the-sensors).

## Does it read other IMUs, such as the BMI270 or BMI323?

No. Each chip needs its own code: the driver reads the BMI160 only. There is a driver for each of Bosch's IMUs: vscpl2drv-rpi-bmi08x (BMI085 and BMI088), vscpl2drv-rpi-bmi160, vscpl2drv-rpi-bmi270 and vscpl2drv-rpi-bmi323.

## Does it work on other computers than the Raspberry Pi?

Yes, on any Linux computer with I²C (i2c-dev) or SPI (spidev), such as BeagleBone, Orange Pi or Rock Pi boards.

## Where do I find the VSCP level II driver API specification?

[Here](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

## Which license is used?

The driver code is released under the MIT license. The documentation is licensed under Creative Commons BY 4.0.

[filename](./bottom-copyright.md ':include')
