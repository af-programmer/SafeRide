#include "Pattern.h"

namespace Pattern {

namespace {
  // Right arrow, MSB = leftmost column.
  const uint8_t ARROW_RIGHT[Config::MATRIX_ROWS] PROGMEM =
      {0x08, 0x04, 0x02, 0xFF, 0xFF, 0x02, 0x04, 0x08};

  // Progressive reveal from tail to tip; the last step is blank (blink gap).
  const uint8_t ARROW_REVEAL[ARROW_STEPS] PROGMEM = {0xC0, 0xF0, 0xFC, 0xFF, 0x00};

  uint8_t reverseBits(uint8_t value) {
    uint8_t result = 0;
    for (uint8_t i = 0; i < 8; i++) {
      result = (result << 1) | (value & 1U);
      value >>= 1;
    }
    return result;
  }
}

Frame blank() { Frame f = {}; return f; }

Frame filled() {
  Frame f;
  for (uint8_t r = 0; r < Config::MATRIX_ROWS; r++) f.row[r] = 0xFF;
  return f;
}

Frame positionLight() {
  Frame f = {};
  f.row[6] = 0x7E;
  f.row[7] = 0x7E;
  return f;
}

Frame warningMark() {
  const uint8_t bits[Config::MATRIX_ROWS] = {0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x18, 0x18};
  Frame f;
  for (uint8_t r = 0; r < Config::MATRIX_ROWS; r++) f.row[r] = bits[r];
  return f;
}

Frame arrow(bool pointsRight, uint8_t step) {
  Frame f;
  const uint8_t mask = pgm_read_byte(&ARROW_REVEAL[step % ARROW_STEPS]);
  for (uint8_t r = 0; r < Config::MATRIX_ROWS; r++) {
    const uint8_t bits = pgm_read_byte(&ARROW_RIGHT[r]) & mask;
    f.row[r] = pointsRight ? bits : reverseBits(bits);
  }
  return f;
}

}  // namespace Pattern
