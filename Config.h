/*
 * Config.h - pin map and every tunable constant of SafeRide.
 * Change thresholds, timings and pins HERE only.
 */
#pragma once
#include <Arduino.h>

// ======================= BUILD TARGET =======================
//   1 = Wokwi simulation   0 = real Freenove hardware
// This single switch selects the matrix driver and the sensor directions.
#define BUILD_FOR_WOKWI 0
// ============================================================

// Matrix driver backend:
//   MAX7219 : used in the Wokwi simulation (no raw 8x8 + 74HC595 part exists)
//   74HC595 : the real hardware (two chained shift registers on SPI)
// Both are fed through the same hardware SPI + latch pin.
#define MATRIX_DRIVER_MAX7219 0
#define MATRIX_DRIVER_74HC595 1
#if BUILD_FOR_WOKWI
  #define MATRIX_DRIVER       MATRIX_DRIVER_MAX7219
#else
  #define MATRIX_DRIVER       MATRIX_DRIVER_74HC595
#endif

namespace Pin {
  constexpr uint8_t CANCEL_BUTTON = 2;   // INT0, active LOW
  constexpr uint8_t RED_LED       = 4;
  constexpr uint8_t GREEN_LED     = 5;
  constexpr uint8_t SONAR_TRIG    = 7;
  constexpr uint8_t SONAR_ECHO    = 8;
  constexpr uint8_t BUZZER        = 9;
  constexpr uint8_t MATRIX_LATCH  = 10;  // 595 latch / MAX7219 CS
  // SPI hardware pins: MOSI = 11, SCK = 13 (fixed by the chip)
  // I2C hardware pins: SDA = A4, SCL = A5 (fixed by the chip)
  constexpr uint8_t JOYSTICK_X    = A1;
  constexpr uint8_t LIGHT_SENSOR  = A2;
}

namespace Config {
  // Serial / buses
  constexpr uint32_t SERIAL_BAUD         = 115200;
  constexpr uint8_t  LCD_ADDRESS         = 0x27;
  constexpr uint8_t  LCD_ADDRESS_ALT     = 0x3F;   // some Freenove LCDs use this
  constexpr uint8_t  IMU_ADDRESS         = 0x68;   // MPU6050
  constexpr uint16_t I2C_TIMEOUT_US      = 3000;

  // Task periods
  constexpr uint32_t IMU_PERIOD_MS         = 10;
  constexpr uint32_t IMU_PERIOD_PARKED_MS  = 100;  // low power sampling
  constexpr uint32_t RANGE_PERIOD_MS       = 100;
  constexpr uint32_t JOYSTICK_PERIOD_MS    = 20;
  constexpr uint32_t LCD_PERIOD_MS         = 500;
  constexpr uint32_t TELEMETRY_PERIOD_MS   = 1000;

  // Matrix refresh: 8 rows x 70 Hz, each row slot split into 4 sub-steps
  // (sub-steps give flicker free brightness control without extra hardware)
  constexpr uint8_t  MATRIX_ROWS          = 8;
  constexpr uint8_t  MATRIX_SUBSTEPS      = 4;
  constexpr uint16_t MATRIX_REFRESH_HZ    = 70;
  constexpr uint8_t  NIGHT_DUTY_SUBSTEPS  = 2;     // 2/4 brightness at night

  // Animation timing
  constexpr uint32_t ARROW_STEP_MS        = 120;
  constexpr uint32_t FAST_BLINK_HALF_MS   = 125;   // 4 Hz
  constexpr uint32_t SLOW_BLINK_HALF_MS   = 250;   // 2 Hz

  // Accelerometer: forward axis is X. Flip the sign if the board is mounted
  // the other way around.
  constexpr float    FORWARD_AXIS_SIGN    = 1.0f;
  constexpr float    ACCEL_FILTER_ALPHA   = 0.4f;

  // Mounting tilt / road slope compensation. Gravity leaks into the forward
  // axis whenever the unit is not level, which would look like constant
  // braking. The resting forward value ("baseline") is measured at start-up
  // and then tracked slowly, so only FAST changes (real braking) count.
  constexpr uint8_t  BASELINE_CAL_SAMPLES = 50;      // 0.5 s at start / resume
  constexpr uint32_t BASELINE_TAU_MS      = 8000;    // slow tracking of slopes
  constexpr uint32_t BASELINE_FREEZE_MAX_MS = 5000;  // hold baseline while braking, up to this
  constexpr uint8_t  IMU_FAILS_BEFORE_SAFE = 3;
  constexpr uint32_t IMU_RETRY_PERIOD_MS  = 2000;

  // Sensitivity levels 1..5 (index = level - 1). Level 5 is the most sensitive.
  constexpr uint8_t  SENSITIVITY_MIN      = 1;
  constexpr uint8_t  SENSITIVITY_MAX      = 5;
  constexpr uint8_t  SENSITIVITY_DEFAULT  = 3;
  constexpr float    BRAKE_THRESHOLD_G[5] = {0.45f, 0.35f, 0.28f, 0.22f, 0.16f};
  constexpr float    CRASH_THRESHOLD_G[5] = {3.50f, 3.00f, 2.50f, 2.00f, 1.70f};
  constexpr uint32_t BRAKE_HOLD_MS        = 400;   // keeps the light on briefly

  // Motion / parking
  constexpr float    MOTION_DEADBAND_G    = 0.08f;
  constexpr float    PARKED_WAKE_G        = 0.25f;
  constexpr uint32_t PARK_IDLE_TIMEOUT_MS = 60000;

  // Crash handling
  constexpr uint32_t CRASH_COUNTDOWN_MS   = 10000;
  constexpr uint32_t CANCEL_DEBOUNCE_MS   = 50;

  // Turn signal
  // The X axis is read as 0..1023. Pushing LEFT gives a HIGH value on the
  // Wokwi joystick. On the real module it depends on how it is held:
  // if the arrow on the matrix points the wrong way, flip the hardware value.
  constexpr bool     JOYSTICK_LEFT_IS_HIGH = BUILD_FOR_WOKWI ? true : false;
  // The stick's resting value is measured at power-up (do not touch it then).
  // A side is accepted only when the stick moves far from that centre, and
  // released only when it is back near the centre (no flicker on noise).
  constexpr uint16_t JOYSTICK_SIDE_DELTA   = 300;   // counts from centre = pushed
  constexpr uint16_t JOYSTICK_CENTER_DELTA = 150;   // counts from centre = released
  constexpr uint32_t TURN_AUTO_CANCEL_MS  = 10000;

  // Proximity warning
  constexpr uint16_t PROXIMITY_WARN_CM    = 7;
  constexpr uint16_t PROXIMITY_MIN_CM     = 2;
  constexpr uint16_t BEEP_INTERVAL_NEAR_MS = 120;
  constexpr uint16_t BEEP_INTERVAL_FAR_MS  = 700;
  constexpr uint16_t BEEP_FREQUENCY_HZ    = 1800;
  constexpr uint16_t BEEP_LENGTH_MS       = 60;
  constexpr uint32_t ECHO_TIMEOUT_US      = 8000;  // ~137 cm, never blocks long

  // Ambient light (night mode with hysteresis, on a 0..1023 "brightness" scale)
  // Wokwi photoresistor module: AO falls as light increases -> false.
  // Freenove photoresistor (5V -> LDR -> A2 -> 10k -> GND): rises -> true.
  constexpr bool     LIGHT_RISES_WITH_BRIGHTNESS = BUILD_FOR_WOKWI ? false : true;
  constexpr uint16_t NIGHT_ENTER_BELOW    = 200;
  constexpr uint16_t NIGHT_EXIT_ABOVE     = 350;

  // UART
  constexpr uint8_t  COMMAND_BUFFER_SIZE  = 24;
}
