/*
 * Controller.h - SafeRide state machine. Reads the sensors, decides the
 * system mode and drives every output.
 */
#pragma once

namespace Controller {
  void begin();     // initialise all hardware, start in RIDING
  void update();    // one non-blocking pass; call from loop()
}
