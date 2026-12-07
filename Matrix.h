/*
 * Matrix.h - 8x8 LED matrix driver (SPI + Timer1 ISR row refresh).
 */
#pragma once
#include "Types.h"

namespace Matrix {
  void begin();

  // Sets the picture and its brightness (1..MATRIX_SUBSTEPS).
  void show(const Frame& frame, uint8_t brightnessSubsteps);
}
