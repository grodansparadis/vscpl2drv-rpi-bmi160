// test-rpi-bmi160.cpp
//
// Loads the driver through the VSCP Level II driver API (VSCPOpen, VSCPRead,
// VSCPClose) with simulated sensors and checks the measurement events: the
// ten measurements and their values, types, units and sensor indexes, the
// angles, the classes and codings, the temperature correction, the
// measurement settings (enable, index, guid-id), the ranges, the angular
// rate unit and the average, the interval, autodetection and the error
// event of a sensor that does not answer.
//
// The chip-specific parts are at the top: the rest is the same in all the
// Bosch IMU drivers.
//
// Usage: test-rpi-bmi160 <path to the driver shared library>
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//

#include <dlfcn.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <chrono>
#include <string>
#include <vector>

#include <vscp.h>
#include <vscp-class.h>
#include <vscp-type.h>

// ---- The chips of the driver ----

// The chip a simulated sensor is by default, and its name in "chip"
#define CHIP     "bmi160"
#define CHIPNAME "BMI160"
// A Bosch IMU that is not one of the driver's chips
#define OTHER_CHIP "bmi270"
// The I2C address the simulated sensor does not answer at
#define OTHER_ADDRESS "0x69"
// Extra sensor settings of every sensor (the BMI085/BMI088 gyroscope)
#define SENSOR_EXTRA ""
// Extra settings of an SPI sensor
#define SPI_EXTRA ""
// The accelerometer's 16-bit ranges: 2 g and 16 g, and a range that is refused
#define RANGE_LOW     2
#define RANGE_HIGH    16
#define RANGE_REFUSED 3
#define RANGE_DEFAULT 4
// Temperature resolution (°C)
#define TEMPERATURE_STEP (1.0 / 512)

// The driver API
typedef long (*fnOpen)(const char *, const char *);
typedef int (*fnClose)(long);
typedef int (*fnRead)(long, vscpEvent *, unsigned long);
typedef unsigned long (*fnGetVersion)(void);

static fnOpen pOpen;
static fnClose pClose;
static fnRead pRead;
static fnGetVersion pGetVersion;

static int g_failed = 0;
static int g_passed = 0;

// The driver's GUID
static const uint8_t g_guid[16] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC,
                                    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x00, 0x02 };

struct event_t {
  uint16_t vscp_class;
  uint16_t vscp_type;
  std::vector<uint8_t> data;
  uint8_t guid[16];
};

static void
check(bool ok, const std::string &what)
{
  if (ok) {
    g_passed++;
    printf("PASS: %s\n", what.c_str());
  }
  else {
    g_failed++;
    printf("FAIL: %s\n", what.c_str());
  }
}

// The driver configuration: no autodetection on the real I2C buses, a
// short interval, no logging
static std::string
config(const std::string &extra)
{
  return std::string("{ \"interval\" : 1, \"autodetect\" : false, ") + extra +
         ", \"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }";
}

// Read one event from the driver. Returns false on timeout.
static bool
receive(long h, event_t &e, unsigned long timeout = 3000)
{
  vscpEvent ev;
  memset(&ev, 0, sizeof(ev));
  if (0 != pRead(h, &ev, timeout)) {
    return false;
  }
  e.vscp_class = ev.vscp_class;
  e.vscp_type  = ev.vscp_type;
  e.data.assign(ev.pdata, ev.pdata + ev.sizeData);
  memcpy(e.guid, ev.GUID, 16);
  delete[] ev.pdata;
  return true;
}

// Big endian (MSB first) float and double
static double
getFloat(const uint8_t *p)
{
  uint32_t u = ((uint32_t) p[0] << 24) | ((uint32_t) p[1] << 16) | ((uint32_t) p[2] << 8) | p[3];
  float f;
  memcpy(&f, &u, 4);
  return f;
}

static double
getDouble(const uint8_t *p)
{
  uint64_t u = 0;
  for (int i = 0; i < 8; i++) {
    u = (u << 8) | p[i];
  }
  double d;
  memcpy(&d, &u, 8);
  return d;
}

static bool
near(double a, double b, double rel = 0.005)
{
  return fabs(a - b) <= rel * fabs(b) + 1e-9;
}

// All events of one reading: they come together, the next reading a
// second later
static std::vector<event_t>
reading(long h)
{
  std::vector<event_t> v;
  event_t e;
  if (!receive(h, e)) {
    return v;
  }
  v.push_back(e);
  while (receive(h, e, 300)) {
    v.push_back(e);
  }
  return v;
}

// Open the driver, take the events of its first reading, close it
static std::vector<event_t>
firstReading(const std::string &cfg)
{
  std::vector<event_t> v;
  long h = pOpen(config(cfg).c_str(), (const char *) g_guid);
  if (0 == h) {
    return v;
  }
  v = reading(h);
  pClose(h);
  return v;
}

// The event of a type and CLASS1.MEASUREMENT sensor index (or Level II index)
static const event_t *
find(const std::vector<event_t> &v, uint16_t type, int index)
{
  for (const event_t &e : v) {
    if (e.vscp_type != type) {
      continue;
    }
    int idx = -1;
    if (VSCP_CLASS1_MEASUREMENT == e.vscp_class) {
      idx = e.data[0] & 7;
    }
    else if ((VSCP_CLASS2_MEASUREMENT_FLOAT == e.vscp_class) || (VSCP_CLASS2_MEASUREMENT_STR == e.vscp_class) ||
             (VSCP_CLASS1_MEASUREZONE == e.vscp_class)) {
      idx = e.data[0];
    }
    if ((index < 0) || (idx == index)) {
      return &e;
    }
  }
  return NULL;
}

// CLASS1.MEASUREMENT float: unit and value
static bool
isFloat(const event_t *pe, int unit, double value, double rel = 0.001)
{
  return (NULL != pe) && (VSCP_CLASS1_MEASUREMENT == pe->vscp_class) && (5 == pe->data.size()) &&
         (0xA0 == (pe->data[0] & 0xE0)) && (unit == ((pe->data[0] >> 3) & 3)) &&
         near(getFloat(&pe->data[1]), value, rel);
}

// A normalized integer (data coding byte, exponent byte, signed integer MSB
// first) of len bytes
static double
getNormalized(const uint8_t *p, size_t len)
{
  if (len < 3) {
    return NAN;
  }
  int64_t n = static_cast<int8_t>(p[2]);
  for (size_t i = 3; i < len; i++) {
    n = n * 256 + p[i];
  }
  double v = static_cast<double>(n);
  double f = pow(10.0, p[1] & 0x1F);
  return (p[1] & 0x80) ? v / f : v * f;
}

// The formulas of the driver (degrees)
static const double G = 9.80665;

static void
angles(double x, double y, double z, double &pitch, double &roll, double &tilt)
{
  pitch = atan2(-x, sqrt(y * y + z * z)) * 180 / M_PI;
  roll  = atan2(y, z) * 180 / M_PI;
  tilt  = acos(z / sqrt(x * x + y * y + z * z)) * 180 / M_PI;
}

// The value of a CLASS1.MEASUREMENT float event (NAN if there is none)
static double
value(const event_t *pe)
{
  return ((NULL != pe) && (5 == pe->data.size())) ? getFloat(&pe->data[1]) : NAN;
}

// A sensor: "ax,ay,az,gx,gy,gz[,°C][,chip]" (g, °/s)
static std::string
sensor(const std::string &sim, const std::string &extra = "")
{
  std::string e = SENSOR_EXTRA;
  if (!extra.empty()) {
    e += (e.empty() ? "" : ", ") + extra;
  }
  return "\"sensors\" : [ { \"device\" : \"simulate:" + sim + "\"" + (e.empty() ? "" : ", " + e) + " } ]";
}

// A rate in °/s in rpm
static double
rpm(double dps)
{
  return dps / 6.0;
}

// Acceleration x, y, z (in g) at indexes 0-2, the angular rate (°/s) at
// 0-2 in rpm and the angles at 3-5 (°)
static bool
isReading(const std::vector<event_t> &v,
          double x,
          double y,
          double z,
          double gx,
          double gy,
          double gz,
          double rel = 0.002)
{
  double pitch, roll, tilt;
  angles(x, y, z, pitch, roll, tilt);
  return isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, x * G, rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1), 0, y * G, rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 2), 0, z * G, rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, rpm(gx), rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 3, rpm(gy), rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 2), 3, rpm(gz), rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), 1, pitch, rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), 1, roll, rel) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 1, tilt, rel);
}

// The temperature at index 6 in °C, to the chip's resolution
static bool
isTemperature(const std::vector<event_t> &v, double t)
{
  double r = value(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6));
  return fabs(r - t) <= TEMPERATURE_STEP;
}

int
main(int argc, char *argv[])
{
  // Unbuffered: if the test is stopped, what it printed is not lost
  setvbuf(stdout, NULL, _IONBF, 0);

  if (argc < 2) {
    fprintf(stderr, "Usage: %s <path to the driver>\n", argv[0]);
    return 2;
  }

  void *lib = dlopen(argv[1], RTLD_NOW);
  if (NULL == lib) {
    fprintf(stderr, "Failed to load %s: %s\n", argv[1], dlerror());
    return 2;
  }

  pOpen       = (fnOpen) dlsym(lib, "VSCPOpen");
  pClose      = (fnClose) dlsym(lib, "VSCPClose");
  pRead       = (fnRead) dlsym(lib, "VSCPRead");
  pGetVersion = (fnGetVersion) dlsym(lib, "VSCPGetVersion");
  if (!pOpen || !pClose || !pRead || !pGetVersion) {
    fprintf(stderr, "The driver does not have the Level II driver API\n");
    return 2;
  }
  printf("Driver version 0x%08lX\n", pGetVersion());

  std::vector<event_t> v;
  const event_t *pe;
  const std::string sim = sensor("0.5,-0.25,0.75,90,-45,12.5,31");
  double pitch, roll, tilt;
  angles(0.5, -0.25, 0.75, pitch, roll, tilt);

  // ---- The ten measurements, CLASS1.MEASUREMENT float ----

  v = firstReading(sim);
  check(10 == v.size(), "Ten measurement events in a reading");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 0.5 * G),
        "Acceleration x, index 0, m/s²: " + std::to_string(0.5 * G));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1), 0, -0.25 * G),
        "Acceleration y, index 1, m/s²: " + std::to_string(-0.25 * G));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 2), 0, 0.75 * G),
        "Acceleration z, index 2, m/s²: " + std::to_string(0.75 * G));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, 15, 0.002),
        "Angular rate x, frequency index 0, rpm: 90 °/s is 15 rpm");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 3, -7.5, 0.002),
        "Angular rate y, frequency index 1, rpm: -45 °/s is -7.5 rpm");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 2), 3, rpm(12.5), 0.005),
        "Angular rate z, frequency index 2, rpm: 12.5 °/s is " + std::to_string(rpm(12.5)) + " rpm");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), 1, pitch), "Pitch, index 3, degree: " + std::to_string(pitch));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), 1, roll), "Roll, index 4, degree: " + std::to_string(roll));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 1, tilt), "Tilt, index 5, degree: " + std::to_string(tilt));
  check(isTemperature(v, 31) && (1 == ((find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6)->data[0] >> 3) & 3)),
        "Chip temperature, index 6, °C: 31");
  check((10 == v.size()) && (0 == memcmp(v[0].guid, g_guid, 16)), "The events have the driver's GUID");

  // ---- The chip ----

  v = firstReading(sensor("0.5,-0.25,0.75,90,-45,12.5,31," CHIP, "\"chip\" : \"" CHIP "\""));
  check((10 == v.size()) && isReading(v, 0.5, -0.25, 0.75, 90, -45, 12.5, 0.005) && isTemperature(v, 31),
        "\"chip\" : \"" CHIP "\": the same reading");

  v = firstReading(sensor("-0.3,0.4,-0.85,-1500,700,-250,-12.5", "\"chip\" : \"auto\""));
  check((10 == v.size()) && isReading(v, -0.3, 0.4, -0.85, -1500, 700, -250, 0.005),
        "\"chip\" : \"auto\": -0.3, 0.4, -0.85 g, -1500, 700, -250 °/s");
  check(isTemperature(v, -12.5), "... -12.5 °C");

  v = firstReading(sensor("0,0,1,0,0,0,-40"));
  check(isTemperature(v, -40), "-40 °C");

  v = firstReading(sensor("0,0,1,0,0,0,85"));
  check(isTemperature(v, 85), "85 °C");

  // ---- Angles ----

  v = firstReading(sensor("0,0,1,0,0,0"));
  check((10 == v.size()) && (fabs(value(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3))) < 1e-6) &&
          (fabs(value(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4))) < 1e-6) &&
          (fabs(value(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5))) < 1e-6) &&
          (0 == value(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0))) && isTemperature(v, 25),
        "Flat and still: pitch, roll, tilt and angular rate 0; temperature 25 °C by default");

  v = firstReading(sensor("0,0,-1,0,0,0"));
  check((fabs(value(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3))) < 1e-6) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), 1, 180) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 1, 180),
        "Upside down: roll 180°, tilt 180°");

  v = firstReading(sensor("1,0,0,0,0,0"));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), 1, -90) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 1, 90),
        "x up: pitch -90°, tilt 90°");

  v = firstReading(sensor("0,1,0,0,0,0"));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), 1, 90) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 1, 90),
        "y up: roll 90°, tilt 90°");

  v = firstReading(sensor("0,0,0.05,30,0,0"));
  check((7 == v.size()) && !find(v, VSCP_TYPE_MEASUREMENT_ANGLE, -1) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 2), 0, 0.05 * G, 0.005) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, 5, 0.002),
        "Free fall (0.05 g): no angles; the acceleration, angular rate and temperature are sent");

  v = firstReading(sim + ", \"angle-unit\" : \"radian\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), 0, pitch * M_PI / 180) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 0, tilt * M_PI / 180),
        "Angle unit radian: unit 0, pitch " + std::to_string(pitch * M_PI / 180) + " rad");

  // ---- Angular rate ----

  v = firstReading(sim + ", \"angular-rate-unit\" : \"Hz\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 0, 0.25, 0.002) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 0, -0.125, 0.002),
        "Angular rate unit Hz: unit 0, 90 °/s is 0.25 revolutions per second");

  v = firstReading(sim + ", \"angular-rate-unit\" : \"deg/s\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, 15, 0.002),
        "Angular rate unit deg/s is refused: rpm is used");

  v = firstReading(sensor("0,0,1,200,-130,1") + ", \"gyro-range\" : 125");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, rpm(125.0 * 32767 / 32768), 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 3, rpm(-125), 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 2), 3, rpm(1), 0.001),
        "Gyro range 125 °/s: 200 and -130 °/s read as the ends of the range, 1 °/s to 0.004 °/s");

  v = firstReading(sensor("0,0,1,400,-0.5,0") + ", \"gyro-range\" : 500");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, rpm(400), 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 3, rpm(-0.5), 0.05),
        "Gyro range 500 °/s: 400 and -0.5 °/s");

  v = firstReading(sensor("0,0,1,1500,0,0") + ", \"gyro-range\" : 300");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, rpm(1500), 0.0001),
        "Gyro range 300 is refused: 2000 °/s is used (1500 °/s reads)");

  // ---- Measurement settings ----

  v = firstReading(sensor("3,-1,0.5,0,0,0") + ", \"range\" : " + std::to_string(RANGE_LOW));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, RANGE_LOW * G * 32767 / 32768, 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1), 0, -G, 0.0001),
        "Range " + std::to_string(RANGE_LOW) + " g: 3 g reads as the end of the range");

  v = firstReading(sensor("12,-7.5,0.5,0,0,0") + ", \"range\" : " + std::to_string(RANGE_HIGH));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 12 * G, 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1), 0, -7.5 * G, 0.0001),
        "Range " + std::to_string(RANGE_HIGH) + " g: 12 g and -7.5 g");

  v = firstReading(sensor("3.5,0,1,0,0,0") + ", \"range\" : " + std::to_string(RANGE_REFUSED));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 3.5 * G, 0.0001),
        "Range " + std::to_string(RANGE_REFUSED) + " is refused: " + std::to_string(RANGE_DEFAULT) +
          " g is used (3.5 g reads)");

  v = firstReading(sim + ", \"average\" : 5");
  check((10 == v.size()) && isReading(v, 0.5, -0.25, 0.75, 90, -45, 12.5, 0.005),
        "Average of 5 samples: the same reading");

  v = firstReading(sim + ", \"average\" : 51");
  check(10 == v.size(), "Average 51 is refused: one sample is used");

  // ---- Settings ----

  v = firstReading(sim + ", \"temperature-correction\" : 2.5");
  check(isTemperature(v, 28.5), "Temperature correction 2.5: 28.5");

  v  = firstReading(sim + ", \"measurements\" : { \"temperature\" : { \"index\" : 7, \"guid-id\" : 258 }, "
                          "\"tilt\" : false, \"roll\" : { \"enable\" : false }, \"angular-rate-z\" : false, "
                          "\"angular-rate-y\" : { \"index\" : 5 } }");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 7);
  check((7 == v.size()) && (NULL != pe) && (1 == pe->guid[14]) && (2 == pe->guid[15]) &&
          (0 == memcmp(pe->guid, g_guid, 14)) && !find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4) &&
          !find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5) && !find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 2) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 5), 3, -7.5, 0.002),
        "Measurements: temperature index 7 with GUID id 0x0102; tilt, roll and angular rate z off; "
        "angular rate y at index 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0);
  check((NULL != pe) && (0 == memcmp(pe->guid, g_guid, 16)), "... the others keep the driver's GUID");

  v = firstReading(sim + ", \"measurements\" : { \"spin\" : false }");
  check(10 == v.size(), "Measurement \"spin\" is refused: all are sent");

  v  = firstReading(sensor("0.5,-0.25,0.75,90,-45,12.5,31", "\"index\" : 8, \"zone\" : 4, \"subzone\" : 5") +
                   ", \"vscp-class\" : 1060");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 10);
  check((10 == v.size()) && (NULL != pe) && (12 == pe->data.size()) && (4 == pe->data[1]) && (5 == pe->data[2]) &&
          (0 == pe->data[3]) && near(getDouble(&pe->data[4]), 0.75 * G, 0.0001),
        "Sensor index 8, zone 4, subzone 5: acceleration z at index 10");
  pe = find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 9);
  check((NULL != pe) && (3 == pe->data[3]) && near(getDouble(&pe->data[4]), -7.5, 0.002),
        "... angular rate y at index 9, rpm");

  // ---- Units, classes and codings ----

  v = firstReading(sim + ", \"temperature-unit\" : \"K\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6), 0, 304.15, 0.0001),
        "Temperature unit K: 304.15 K, unit 0");

  v = firstReading(sim + ", \"temperature-unit\" : \"F\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6), 2, 87.8, 0.0001), "Temperature unit F: 87.8 °F, unit 2");

  v  = firstReading(sim + ", \"vscp-class\" : 1060, \"zone\" : 4, \"subzone\" : 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5);
  check((10 == v.size()) && (NULL != pe) && (VSCP_CLASS2_MEASUREMENT_FLOAT == pe->vscp_class) &&
          (12 == pe->data.size()) && (4 == pe->data[1]) && (5 == pe->data[2]) && (1 == pe->data[3]) &&
          near(getDouble(&pe->data[4]), tilt, 0.0001),
        "CLASS2.MEASUREMENT_FLOAT: tilt index 5, zone 4, subzone 5, degree");

  v  = firstReading(sim + ", \"vscp-class\" : 1040");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1);
  check((NULL != pe) && (VSCP_CLASS2_MEASUREMENT_STR == pe->vscp_class) && (0 == pe->data[3]) &&
          near(atof(std::string(pe->data.begin() + 4, pe->data.end()).c_str()), -0.25 * G, 0.0005),
        "CLASS2.MEASUREMENT_STR: acceleration y");

  v  = firstReading(sim + ", \"vscp-class\" : 65, \"zone\" : 4, \"subzone\" : 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4);
  check((10 == v.size()) && (NULL != pe) && (VSCP_CLASS1_MEASUREZONE == pe->vscp_class) && (4 == pe->data[1]) &&
          (5 == pe->data[2]) && (pe->data.size() >= 6) && (pe->data.size() <= 8) && (0x88 == pe->data[3]) &&
          near(getNormalized(&pe->data[3], pe->data.size() - 3), roll, 0.0005),
        "CLASS1.MEASUREZONE: roll index 4, zone 4, subzone 5, degree, " +
          (pe ? std::to_string(getNormalized(&pe->data[3], pe->data.size() - 3)) : std::string("-")));

  v = firstReading(sim + ", \"vscp-class\" : 70");
  check((10 == v.size()) && (VSCP_CLASS1_MEASUREMENT32 == v[0].vscp_class) && (4 == v[0].data.size()),
        "CLASS1.MEASUREMENT32: 4 bytes");

  v = firstReading(sim + ", \"vscp-class\" : 60");
  check((10 == v.size()) && (VSCP_CLASS1_MEASUREMENT64 == v[0].vscp_class) && (8 == v[0].data.size()),
        "CLASS1.MEASUREMENT64: 8 bytes");

  v  = firstReading(sim + ", \"coding\" : \"string\"");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6);
  check((NULL != pe) && (0x40 == (pe->data[0] & 0xE0)) &&
          near(atof(std::string(pe->data.begin() + 1, pe->data.end()).c_str()), 31, 0.001),
        "CLASS1.MEASUREMENT, string coding: \"31\"");

  v  = firstReading(sim + ", \"coding\" : \"normalized\"");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1);
  check((10 == v.size()) && (NULL != pe) && (0x81 == pe->data[0]) && (pe->data.size() >= 3) &&
          near(getNormalized(pe->data.data(), pe->data.size()), -0.25 * G, 0.0005),
        "CLASS1.MEASUREMENT, normalized integer coding: acceleration y " +
          (pe ? std::to_string(getNormalized(pe->data.data(), pe->data.size())) : std::string("-")));
  pe = find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1);
  check((NULL != pe) && (0x99 == pe->data[0]) && near(getNormalized(pe->data.data(), pe->data.size()), -7.5, 0.002),
        "... angular rate y (negative), rpm " +
          (pe ? std::to_string(getNormalized(pe->data.data(), pe->data.size())) : std::string("-")));
  pe = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3);
  check((NULL != pe) && (0x8B == pe->data[0]) && near(getNormalized(pe->data.data(), pe->data.size()), pitch, 0.0005),
        "... pitch (negative) " +
          (pe ? std::to_string(getNormalized(pe->data.data(), pe->data.size())) : std::string("-")));
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6);
  check((NULL != pe) && (0x8E == pe->data[0]) && near(getNormalized(pe->data.data(), pe->data.size()), 31, 0.001),
        "... temperature 31 °C");

  // ---- Logging ----

  {
    // A log file that cannot be opened must not stop the driver
    std::string cfg = "{ \"interval\" : 1, \"autodetect\" : false, "
                      "\"sensors\" : [ { \"device\" : \"simulate:0,0,1,0,0,0\" } ], "
                      "\"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : true, "
                      "\"file-path\" : \"/does-not-exist/vscpl2drv-test.log\" } }";
    long h          = pOpen(cfg.c_str(), (const char *) g_guid);
    check(0 != h, "A log file that cannot be opened: VSCPOpen still works");
    if (h) {
      check(!reading(h).empty(), "A log file that cannot be opened: readings are sent");
      pClose(h);
    }
  }

  // ---- Interval ----

  {
    long h = pOpen(config(sim).c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with interval 1 s");
    if (h) {
      reading(h);
      auto t0 = std::chrono::steady_clock::now();
      int n   = 0;
      for (int i = 0; i < 3; i++) {
        if (10 == reading(h).size()) {
          n++;
        }
      }
      // reading() waits 0.3 s after the last event of each reading
      double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      printf("      3 readings in %.2f s\n", s);
      check((3 == n) && (s > 2.5) && (s < 3.6), "Readings 1 s apart");
      pClose(h);
    }
  }

  // ---- Errors ----

  event_t e;
  {
    // A configured sensor is used even if it does not answer (it may get
    // power later): it is reported with CLASS1.ERROR
    long h =
      pOpen(config(sensor("none", "\"index\" : 6, \"zone\" : 1, \"subzone\" : 2")).c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with a configured sensor that does not answer");
    if (h) {
      bool ok = receive(h, e);
      check(ok && (VSCP_CLASS1_ERROR == e.vscp_class) && (VSCP_TYPE_ERROR_HARDWARE == e.vscp_type) &&
              (3 == e.data.size()) && (6 == e.data[0]) && (1 == e.data[1]) && (2 == e.data[2]),
            "Sensor not answering: CLASS1.ERROR hardware error, index 6, zone 1, subzone 2");
      check(!receive(h, e, 2500), "... reported once");
      pClose(h);
    }
  }

  {
    long h = pOpen(config(sensor("0,0,1,0,0,0", "\"address\" : \"" OTHER_ADDRESS "\", \"index\" : 3")).c_str(),
                   (const char *) g_guid);
    if (h) {
      bool ok = receive(h, e);
      check(ok && (VSCP_CLASS1_ERROR == e.vscp_class) && (3 == e.data[0]),
            "Address \"" OTHER_ADDRESS "\": the sensor is looked for there (nothing answers: CLASS1.ERROR)");
      pClose(h);
    }
    else {
      check(false, "VSCPOpen with address \"" OTHER_ADDRESS "\"");
    }
  }

  check(0 == pOpen(config(sensor("0,0,1,0,0,0", "\"chip\" : \"" OTHER_CHIP "\"")).c_str(), (const char *) g_guid),
        "\"chip\" : \"" OTHER_CHIP "\" (not one of the driver's chips): VSCPOpen fails");

  check(0 == pOpen(std::string("{ \"autodetect\" : true, \"autodetect-devices\" : [ \"simulate:none\" ], "
                               "\"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }")
                     .c_str(),
                   (const char *) g_guid),
        "Nothing configured and nothing found: VSCPOpen fails");

  check(0 == pOpen(config("\"sensors\" : [ { \"device\" : \"/dev/does-not-exist\" } ]").c_str(), (const char *) g_guid),
        "Missing I2C bus: VSCPOpen fails");

  check(0 == pOpen(config("\"sensors\" : [ { \"device\" : \"/dev/spidev-does-not-exist\", \"chip\" : \"" CHIP
                          "\"" SPI_EXTRA " } ]")
                     .c_str(),
                   (const char *) g_guid),
        "Missing SPI device: VSCPOpen fails");

  check(0 == pOpen(config(sensor("0.5,1,0,0,0")).c_str(), (const char *) g_guid),
        "Bad simulated sensor (five values): VSCPOpen fails");

  check(0 == pOpen(config(sensor("0,0,1,2500,0,0")).c_str(), (const char *) g_guid),
        "Simulated sensor beyond 2000 °/s: VSCPOpen fails");

  // ---- Autodetection ----

  {
    std::string cfg = sensor("0,0,1,0,0,0,20") + ", \"autodetect\" : true, \"vscp-class\" : 1060, "
                                                 "\"autodetect-devices\" : [ \"simulate:none\", "
                                                 "\"simulate:0,0,1,0,0,60,30\", \"simulate:0,-1,0,-30,0,0,22\" ]";
    // config() turns autodetection off, so the configuration is built here
    std::string full = std::string("{ \"interval\" : 1, ") + cfg +
                       ", \"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }";
    long h = pOpen(full.c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with autodetection");
    if (h) {
      v                  = reading(h);
      const event_t *t6  = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6);
      const event_t *t14 = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 14);
      const event_t *t22 = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 22);
      const event_t *r20 = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 20);
      const event_t *z10 = find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 10);
      const event_t *x16 = find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 16);
      check((30 == v.size()) && (NULL != t6) && (fabs(getDouble(&t6->data[4]) - 20) <= TEMPERATURE_STEP) &&
              (NULL != t14) && (fabs(getDouble(&t14->data[4]) - 30) <= TEMPERATURE_STEP) && (NULL != t22) &&
              (fabs(getDouble(&t22->data[4]) - 22) <= TEMPERATURE_STEP) && (NULL != r20) &&
              near(getDouble(&r20->data[4]), -90, 0.0001) && (NULL != z10) &&
              near(getDouble(&z10->data[4]), 10, 0.002) && (NULL != x16) && near(getDouble(&x16->data[4]), -5, 0.002),
            "Configured sensor keeps index 0; the two found get indexes 8 and 16 (10 events each)");
      pClose(h);
    }
  }

  printf("\n%d passed, %d failed\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}
