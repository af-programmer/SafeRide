/*
 * Outputs.h - buzzer and the 16x2 LCD.
 * (The matrix has its own module, Matrix.h; the two LEDs are driven by the
 * Controller because they only mirror the system mode.)
 */
#pragma once
#include "Types.h"

namespace Buzzer {
  void beep(uint16_t frequencyHz, uint16_t lengthMs);          // non-blocking

  // Beeps faster the closer the object is. Call every loop iteration.
  void proximityWarning(uint16_t distanceCm, uint32_t now);
}

namespace Lcd {
  void begin();
  void setBacklight(bool on);
  void showLine(uint8_t row, const char* text);                // pads to 16 chars
}
