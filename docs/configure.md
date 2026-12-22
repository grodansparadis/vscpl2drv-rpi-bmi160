# Configure the driver

The driver is configured with a JSON file, or a JSON string given to the driver in place of the path to the file. Sample files are in the *resources/* folder of the repository, and */usr/local/share/vscpl2drv-rpi-bmi160/bmi160.json* is installed with the driver.

## Adding the driver to the VSCP daemon

Add the driver to the level II driver section of the VSCP daemon configuration file (default */etc/vscp/vscpd.json*):

```json
"drivers" : {
  "level2" : [
    {
      "enable" : true,
      "name" : "motion",
      "path-driver" : "/var/lib/vscp/drivers/level2/libvscpl2drv-rpi-bmi160.so",
      "path-config" : "/etc/vscp/bmi160.json",
      "guid" : "FF:FF:FF:FF:FF:FF:FF:FC:88:99:AA:BB:CC:DD:00:00"
    }
  ]
}
```

| Option | Description |
|--------|-------------|
| `enable` | The driver is loaded if `true`. |
| `name` | A name of your choice for the driver instance. |
| `path-driver` | Path to the driver. |
| `path-config` | Path to the driver configuration file (described below). |
| `guid` | GUID of the driver instance. The measurement events carry it (see `guid-id` below for giving each measurement its own). |

## The configuration file

```json
{
    "debug": false,
    "write": false,
    "rx-filter": "0,0,0,-,0,0,0,-",
    "max-queue-size": 32000,
    "interval": 60,
    "vscp-class": 10,
    "coding": "float",
    "temperature-unit": "C",
    "angle-unit": "degree",
    "angular-rate-unit": "rpm",
    "index": 0,
    "zone": 0,
    "subzone": 0,
    "temperature-correction": 0.0,
    "range": 4,
    "gyro-range": 2000,
    "average": 1,
    "spi-speed": 1000000,
    "autodetect": true,
    "autodetect-devices": [],
    "report-errors": true,
    "measurements": {
        "acceleration-x": { "enable": true, "index": 0, "guid-id": -1 },
        "acceleration-y": { "enable": true, "index": 1, "guid-id": -1 },
        "acceleration-z": { "enable": true, "index": 2, "guid-id": -1 },
        "angular-rate-x": { "enable": true, "index": 0, "guid-id": -1 },
        "angular-rate-y": { "enable": true, "index": 1, "guid-id": -1 },
        "angular-rate-z": { "enable": true, "index": 2, "guid-id": -1 },
        "pitch": { "enable": true, "index": 3, "guid-id": -1 },
        "roll": { "enable": true, "index": 4, "guid-id": -1 },
        "tilt": { "enable": true, "index": 5, "guid-id": -1 },
        "temperature": { "enable": true, "index": 6, "guid-id": -1 }
    },
    "sensors": [],
    "logging": {
        "console-enable-log": false,
        "console-log-level": "info",
        "console-pattern": "[vscpl2drv-rpi-bmi160 %c] [%^%l%$] %v",
        "file-enable-log": true,
        "file-log-level": "info",
        "file-pattern": "[vscpl2drv-rpi-bmi160 %c] [%^%l%$] %v",
        "file-path": "/var/log/vscp/vscpl2drv-rpi-bmi160.log",
        "file-max-size": 5242880,
        "file-max-files": 7
    }
}
```

### Readings

| Option | Default | Description |
|--------|---------|-------------|
| `interval` | 60 | Seconds between the readings. Decimals are allowed; the least is 1. |
| `vscp-class` | 10 | Class of the measurement events, see [Events](./using.md#measurement-events). |
| `coding` | `"float"` | Data coding of CLASS1.MEASUREMENT: `"float"`, `"string"` or `"normalized"`. |
| `temperature-unit` | `"C"` | Unit of the temperature: `"C"` (°C, unit 1), `"K"` (kelvin, unit 0) or `"F"` (°F, unit 2). |
| `angle-unit` | `"degree"` | Unit of the pitch, roll and tilt: `"degree"` (unit 1) or `"radian"` (unit 0). |
| `angular-rate-unit` | `"rpm"` | Unit of the angular rates: `"rpm"` (revolutions per minute, unit 3) or `"Hz"` (revolutions per second, unit 0). |
| `report-errors` | true | Send [CLASS1.ERROR](./using.md#error-events) when a sensor stops answering. |

The acceleration is sent in its standard unit, m/s² (unit 0). 1 g is 9.80665 m/s².

VSCP has no measurement type for angular velocity, so the angular rate is sent as a frequency: a turn of 360° a second is 1 Hz, or 60 rpm, and 1 rpm is 6 °/s. A turn the other way is negative.

### Temperature correction

| Option | Default | Description |
|--------|---------|-------------|
| `temperature-correction` | 0 | Subtracted from the chip temperature, in °C. It can also be set for each sensor in `sensors`. |

The temperature is that of the chip, measured to tell its own drift. The BMI160 gives it as a 16-bit value, 1/512 °C a step. It follows the air around the board only roughly.

### Measurements

Each of the ten measurements can be turned off, given its own sensor index, and given its own GUID:

```json
"measurements" : {
  "tilt" : { "enable" : true, "index" : 5, "guid-id" : 5 },
  "temperature" : false
}
```

| Measurement | Default index | |
|-------------|---------------|-|
| `acceleration-x` | 0 | Acceleration along the chip's x axis, m/s² |
| `acceleration-y` | 1 | Acceleration along y |
| `acceleration-z` | 2 | Acceleration along z |
| `angular-rate-x` | 0 | Angular rate about x, rpm or Hz (a frequency: another type than the acceleration, so the same index) |
| `angular-rate-y` | 1 | Angular rate about y |
| `angular-rate-z` | 2 | Angular rate about z |
| `pitch` | 3 | Rotation about y, from the gravity: -90° to 90° |
| `roll` | 4 | Rotation about x, from the gravity: -180° to 180° |
| `tilt` | 5 | Angle between the z axis and the vertical: 0° (flat, face up) to 180° (upside down) |
| `temperature` | 6 | Chip temperature, minus `temperature-correction` |

| Option | Default | Description |
|--------|---------|-------------|
| `enable` | true | Send the measurement. `"tilt" : false` is short for `"tilt" : { "enable" : false }`. |
| `index` | see above | Sensor index of the measurement. The sensor's `index` is added to it. |
| `guid-id` | -1 | -1: the event has the driver's GUID. 0-65535: the two last bytes of the GUID are set to this number (MSB first), so the measurement has a GUID of its own. |

Only the measurements given are changed; the others keep their settings. See [Events](./using.md#the-measurements) for how they are worked out.

### How the sensor measures

| Option | Default | Description |
|--------|---------|-------------|
| `range` | 4 | Accelerometer range in g: 2, 4, 8 or 16. A larger range takes harder shakes and knocks; a smaller one gives finer steps. Accelerations beyond it read as the end of the range. |
| `gyro-range` | 2000 | Gyroscope range in °/s: 125, 250, 500, 1000 or 2000. Turns faster than it read as the end of the range. |
| `average` | 1 | Samples averaged in each reading, 1-50. The chip measures at 100 Hz, and the driver reads a sample every 20 ms: 10 samples take 0.2 s. More samples give steadier values. |
| `spi-speed` | 1000000 | SPI clock in Hz. |

The chip measures all the time at 100 Hz (accelerometer in normal mode with 4 samples averaged, gyroscope in normal mode with its normal filter). Each reading is the newest sample, or the average of `average` samples. A reading shows where the chip is pointed and how fast it turns at that moment: it does not catch a knock or a turn between two readings, and the driver does not add up the angular rate into an angle.

The step in a reading is the range over 32768: with ±4 g, 0.12 mg, and with ±2000 °/s, 0.061 °/s (0.01 rpm).

### Finding the sensors

| Option | Default | Description |
|--------|---------|-------------|
| `autodetect` | true | Look for sensors when the driver starts. |
| `autodetect-devices` | `[]` | The I²C buses to look at. Empty: all `/dev/i2c-*`. |
| `index` | 0 | Added to the measurements' indexes. Each sensor found gets the first free one of `index`, `index` + 8, `index` + 16, ... |
| `zone`, `subzone` | 0 | Zone and subzone of the events. |

Autodetection reads the chip id at 0x68 and 0x69 on each bus and uses the chips with chip id 0xD1 (BMI160). Other chips at those addresses, such as other IMUs and real-time clocks (InvenSense's MPU-6050 and MPU-9250, the DS1307 and DS3231 clocks, and Bosch's BMI270 and BMI323, read with their own drivers), are left alone. SPI sensors are not looked for, since an SPI device does not tell what is on it: list them in `sensors`. The sensors are found in bus number order, then address order. The log tells which bus and address got which index.

CLASS1.MEASUREMENT has sensor indexes 0-7 only, and one sensor uses seven (0-6). With more than one sensor use class 65, 1040 or 1060 (index 0-255, and zone and subzone), give the sensors different `zone` or `subzone` with those classes, or give the measurements their own GUIDs with `guid-id`.

### Sensors

Sensors listed in `sensors` are always used, also when autodetection is off:

```json
"sensors" : [
  { "device" : "/dev/i2c-1", "address" : "0x69", "name" : "arm", "zone" : 1 },
  { "device" : "/dev/spidev0.0", "chip" : "bmi160", "name" : "robot", "index" : 8,
    "measurements" : { "temperature" : false } }
]
```

| Option | Default | Description |
|--------|---------|-------------|
| `device` | (required) | The I²C bus, `/dev/i2c-N`, or the SPI device, `/dev/spidevB.C`. |
| `chip` | `"auto"` | `"bmi160"`, or `"auto"` to tell from the chip id. Then a chip that is not the one given is refused. |
| `address` | 0x68 | The I²C address, as a number (104) or a string (`"0x68"`): 0x68 with SDO low, 0x69 with SDO high. Not used with SPI. |
| `name` | the device | Name in the log. |
| `index` | `index` | Added to the measurements' indexes. |
| `zone`, `subzone` | `zone`, `subzone` | Zone and subzone of the events. |
| `temperature-correction` | the driver's | As above, for this sensor. |
| `measurements` | the driver's | As above: only the measurements and options given replace the driver's. |
| `enable` | true | Set to false to leave the sensor out. |

A listed sensor that does not answer is still used: the driver reports it with CLASS1.ERROR and starts sending its readings when it answers. Autodetection skips the bus and address pairs listed in `sensors`. The driver does not start if no sensor is listed and none is found.

### Simulated sensors

For tests without hardware, a device can be `simulate:<x>,<y>,<z>,<rx>,<ry>,<rz>[,<°C>][,<chip>]`, for example `simulate:0,0,1,0,0,30,22.5`: a chip measuring that acceleration in g (-24 to 24; beyond the range it reads as the end of the range), that angular rate in °/s (-2000 to 2000) and that temperature (25 °C if not given). It answers at 0x68. It has the registers Bosch's code uses. `simulate:none` is a missing sensor.

### General

| Option | Default | Description |
|--------|---------|-------------|
| `debug` | false | Log every reading. |
| `write` | false | Not used: the driver has no settings that can be changed remotely. |
| `rx-filter` | all | Filter for the events from the host. The driver does not act on them. |
| `max-queue-size` | 32000 | Maximum number of events in the queues. |

### Logging

| Option | Description |
|--------|-------------|
| `console-enable-log` | Log to the console. |
| `console-log-level` | off, critical, error, warn, info, debug or trace. |
| `console-pattern` | [spdlog pattern](https://github.com/gabime/spdlog/wiki/3.-Custom-formatting). |
| `file-enable-log` | Log to a file. |
| `file-log-level` | off, critical, error, warn, info, debug or trace. |
| `file-pattern` | spdlog pattern. |
| `file-path` | The log file. The user that runs the driver must be allowed to write it. |
| `file-max-size` | Size in bytes at which the file is rotated. |
| `file-max-files` | Number of rotated files kept. |

[filename](./bottom-copyright.md ':include')
