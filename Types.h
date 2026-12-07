/*
 * Types.h - shared types and tiny utilities used by several modules.
 */
#pragma once
#include <Arduino.h>
#include "Config.h"

enum class SystemMode : uint8_t {
  PARKED, RIDING, LEFT_TURN, RIGHT_TURN, BRAKING,
  COUNTDOWN_CRASH, SOS, MODE_SAFE
};

enum class TurnSignal : uint8_t { NONE, LEFT, RIGHT };

// One picture for the 8x8 matrix. MSB of each row byte = leftmost column.
struct Frame {
  uint8_t row[Config::MATRIX_ROWS];
};

namespace Util {
  // True once "now" has reached "deadline" (safe across millis() rollover).
  inline bool reached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
  }

  // Fires at most once per period; never "catches up" after a long pause.
  struct Periodic {
    uint32_t periodMs;
    uint32_t lastMs;
    bool due(uint32_t now) {
      if (now - lastMs < periodMs) return false;
      lastMs = now;
      return true;
    }
  };
}
