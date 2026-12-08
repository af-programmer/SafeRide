#include "Sensors.h"
#include <Wire.h>

// ----- I2C bus ----------------------------------------------------------
namespace I2cBus {
  void begin() {
    Wire.begin();
#ifdef WIRE_HAS_TIMEOUT
    Wire.setWireTimeout(Config::I2C_TIMEOUT_US, true);   // a dead bus must never hang us
#endif
  }
}

// ----- MPU6050 accelerometer (raw registers, no library) -----------------
namespace Imu {
  namespace {
    constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
    constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
    constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
    constexpr uint8_t ACCEL_RANGE_8G   = 0x10;       // AFS_SEL = 2
    constexpr float   LSB_PER_G        = 4096.0f;    // +-8 g range (crash needs > 2 g)

    bool writeRegister(uint8_t reg, uint8_t value) {
      Wire.beginTransmission(Config::IMU_ADDRESS);
      Wire.write(reg);
      Wire.write(value);
      return Wire.endTransmission() == 0;
    }

    int16_t readInt16() {
      const uint8_t high = Wire.read();
      const uint8_t low  = Wire.read();
      return static_cast<int16_t>((high << 8) | low);
    }
  }

  bool begin() {
    return writeRegister(REG_PWR_MGMT_1, 0x00) &&           // wake up
           writeRegister(REG_ACCEL_CONFIG, ACCEL_RANGE_8G); // +-8 g
  }

  bool read(Reading& out) {
    Wire.beginTransmission(Config::IMU_ADDRESS);
    Wire.write(REG_ACCEL_XOUT_H);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(Config::IMU_ADDRESS, static_cast<uint8_t>(6)) != 6) return false;

    out.xG = readInt16() / LSB_PER_G;
    out.yG = readInt16() / LSB_PER_G;
    out.zG = readInt16() / LSB_PER_G;
    return true;
  }

  float forwardG(const Reading& r)   { return Config::FORWARD_AXIS_SIGN * r.xG; }
  float magnitudeG(const Reading& r) { return sqrtf(r.xG * r.xG + r.yG * r.yG + r.zG * r.zG); }
}

// ----- HC-SR04 rear distance sensor ---------------------------------------
namespace Rangefinder {
  void begin() {
    pinMode(Pin::SONAR_TRIG, OUTPUT);
    pinMode(Pin::SONAR_ECHO, INPUT);
    digitalWrite(Pin::SONAR_TRIG, LOW);
  }

  // Bounded wait (pulseIn timeout), so it can never block the system.
  uint16_t readCm() {
    digitalWrite(Pin::SONAR_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(Pin::SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(Pin::SONAR_TRIG, LOW);

    const unsigned long echoUs = pulseIn(Pin::SONAR_ECHO, HIGH, Config::ECHO_TIMEOUT_US);
    if (echoUs == 0) return NO_ECHO;
    return static_cast<uint16_t>(echoUs / 58UL);
  }
}

// ----- Joystick -----------------------------------------------------------
namespace Joystick {
  namespace {
    int16_t center = 512;
  }

  void begin() {
    // Average a few samples of the resting stick. A value far from mid-scale
    // means it was held or is not wired: keep the nominal 512 then.
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 16; i++) { sum += analogRead(Pin::JOYSTICK_X); delay(2); }
    const int16_t measured = static_cast<int16_t>(sum / 16);
    center = (measured > 312 && measured < 712) ? measured : 512;
  }

  int16_t centerValue() { return center; }

  Direction read() {
    static Direction state = Direction::CENTER;
    const int16_t offset = static_cast<int16_t>(analogRead(Pin::JOYSTICK_X)) - center;
    const Direction lowSide  = Config::JOYSTICK_LEFT_IS_HIGH ? Direction::RIGHT : Direction::LEFT;
    const Direction highSide = Config::JOYSTICK_LEFT_IS_HIGH ? Direction::LEFT  : Direction::RIGHT;
    if (offset < -static_cast<int16_t>(Config::JOYSTICK_SIDE_DELTA))      state = lowSide;
    else if (offset > static_cast<int16_t>(Config::JOYSTICK_SIDE_DELTA))  state = highSide;
    else if (abs(offset) < static_cast<int16_t>(Config::JOYSTICK_CENTER_DELTA)) state = Direction::CENTER;
    // in between: keep the previous state
    return state;
  }
}

// ----- Ambient light ------------------------------------------------------
namespace AmbientLight {
  uint16_t readRaw() { return analogRead(Pin::LIGHT_SENSOR); }

  // Schmitt trigger: avoids flicker between day and night near the threshold.
  bool isNight(uint16_t raw, bool wasNight) {
    const uint16_t brightness = Config::LIGHT_RISES_WITH_BRIGHTNESS ? raw : (1023 - raw);
    if (wasNight) return brightness < Config::NIGHT_EXIT_ABOVE;
    return brightness < Config::NIGHT_ENTER_BELOW;
  }
}

// ----- Cancel button ------------------------------------------------------
namespace CancelButton {
  namespace {
    volatile bool     pending = false;
    volatile uint32_t pressedAtUs = 0;
    volatile uint32_t lastAcceptedMs = 0;

    void onInterrupt() {
      const uint32_t nowMs = millis();
      if (nowMs - lastAcceptedMs < Config::CANCEL_DEBOUNCE_MS) return;
      lastAcceptedMs = nowMs;
      pressedAtUs = micros();
      pending = true;
    }
  }

  void begin() {
    pinMode(Pin::CANCEL_BUTTON, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(Pin::CANCEL_BUTTON), onInterrupt, FALLING);
  }

  bool consume(uint32_t& pressTimeUs) {
    noInterrupts();
    const bool wasPressed = pending;
    pressTimeUs = pressedAtUs;
    pending = false;
    interrupts();
    return wasPressed;
  }
}
