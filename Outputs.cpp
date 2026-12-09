#include "Outputs.h"
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ----- Passive buzzer -------------------------------------------------------
namespace Buzzer {
  void beep(uint16_t frequencyHz, uint16_t lengthMs) {
    tone(Pin::BUZZER, frequencyHz, lengthMs);       // non-blocking (Timer2)
  }

  void proximityWarning(uint16_t distanceCm, uint32_t now) {
    static uint32_t lastBeepMs = 0;
    const uint16_t clamped = constrain(distanceCm, Config::PROXIMITY_MIN_CM,
                                       Config::PROXIMITY_WARN_CM);
    const uint32_t interval = map(clamped, Config::PROXIMITY_MIN_CM, Config::PROXIMITY_WARN_CM,
                                  Config::BEEP_INTERVAL_NEAR_MS, Config::BEEP_INTERVAL_FAR_MS);
    if (now - lastBeepMs >= interval) {
      lastBeepMs = now;
      beep(Config::BEEP_FREQUENCY_HZ, Config::BEEP_LENGTH_MS);
    }
  }
}

// ----- 16x2 I2C LCD ---------------------------------------------------------
namespace Lcd {
  namespace {
    LiquidCrystal_I2C device(Config::LCD_ADDRESS, 16, 2);
  }

  void begin() {
    // Freenove LCD backpacks come as 0x27 or 0x3F: use whichever answers.
    Wire.beginTransmission(Config::LCD_ADDRESS);
    if (Wire.endTransmission() != 0) {
      device = LiquidCrystal_I2C(Config::LCD_ADDRESS_ALT, 16, 2);
    }
    device.init();
    device.backlight();
  }

  void setBacklight(bool on) {
    if (on) device.backlight(); else device.noBacklight();
  }

  void showLine(uint8_t row, const char* text) {
    char padded[17];
    snprintf(padded, sizeof(padded), "%-16s", text);   // pad to erase old text
    device.setCursor(0, row);
    device.print(padded);
  }
}
