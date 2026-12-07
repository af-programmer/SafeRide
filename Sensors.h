/*
 * Sensors.h - every input device: accelerometer, distance sensor, joystick,
 * light sensor and the cancel button.
 */
#pragma once
#include "Types.h"

namespace I2cBus {
  void begin();                         // shared by the accelerometer and the LCD
}

namespace Imu {                         // MPU6050 accelerometer
  struct Reading { float xG, yG, zG; };

  bool  begin();                        // wakes the sensor; false if it does not answer
  bool  read(Reading& out);             // false on any I2C failure
  float forwardG(const Reading& r);     // acceleration along the driving direction
  float magnitudeG(const Reading& r);   // total acceleration (1 g at rest)
}

namespace Rangefinder {                 // HC-SR04 rear distance sensor
  constexpr uint16_t NO_ECHO = 0xFFFF;

  void     begin();
  uint16_t readCm();                    // bounded wait, NO_ECHO if nothing in range
}

namespace Joystick {                    // turn signal request
  enum class Direction : uint8_t { CENTER, LEFT, RIGHT };

  void      begin();                    // measures the resting centre
  int16_t   centerValue();
  Direction read();
}

namespace AmbientLight {                // night mode sensor
  uint16_t readRaw();
  bool     isNight(uint16_t raw, bool wasNight);   // with hysteresis
}

namespace CancelButton {                // SOS cancel button (external interrupt)
  void begin();
  bool consume(uint32_t& pressTimeUs);  // true once per press, ISR timestamp
}
