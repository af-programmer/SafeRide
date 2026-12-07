/*
 * Pattern.h - pure functions that build pictures for the 8x8 matrix.
 */
#pragma once
#include "Types.h"

namespace Pattern {
  constexpr uint8_t ARROW_STEPS = 5;      // animation steps of a turn arrow

  Frame blank();
  Frame filled();                          // every LED on (brake / SOS / fault flash)
  Frame positionLight();                   // dim tail bar for night riding
  Frame warningMark();                     // "!" used during the crash countdown
  Frame arrow(bool pointsRight, uint8_t step);   // animated turn arrow
}
