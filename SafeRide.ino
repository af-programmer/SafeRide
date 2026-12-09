/*
 * =====================================================================
 *  SafeRide - smart safety unit for e-scooters / e-bikes
 *  Platform : Arduino Uno (Freenove kit) - runs on Wokwi
 * ---------------------------------------------------------------------
 *  File map
 *    Config.h       pin map + every tunable constant
 *    Types.h        SystemMode, TurnSignal, Frame, small utilities
 *    Matrix.*       8x8 LED matrix: SPI + Timer1 ISR row refresh
 *    Sensors.*      accelerometer, distance sensor, joystick, light sensor,
 *                   cancel button (I2C bus init included)
 *    Outputs.*      buzzer + 16x2 LCD
 *    Comms.*        UART commands, telemetry and events
 *    Pattern.*      pictures for the matrix (arrows, brake, warning ...)
 *    Controller.*   state machine that connects everything
 *    sketch.ino     entry points only
 *
 *  UART commands: ARM, PARK, SENS 1-5, STATUS, RESET, DIAG
 * =====================================================================
 */

#include "Comms.h"
#include "Controller.h"

void setup() {
  Comms::begin();
  Controller::begin();
}

void loop() {
  Controller::update();
}
