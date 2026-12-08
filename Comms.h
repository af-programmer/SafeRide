/*
 * Comms.h - UART: commands in, telemetry and events out.
 *
 * Commands : ARM, PARK, SENS 1-5, STATUS, RESET, DIAG (raw sensor dump)
 * Telemetry: <tag>,ms,mode,forward_mg,distance_cm,light_raw,DAY|NIGHT,sensitivity
 */
#pragma once
#include "Types.h"

namespace Comms {
  enum class CommandType : uint8_t { ARM, PARK, SENS, STATUS, RESET, DIAG, INVALID };
  struct Command { CommandType type; uint8_t argument; };

  void begin();

  // Non-blocking line reader. Returns true when a complete command arrived.
  bool poll(Command& command);

  void replyOk(const __FlashStringHelper* what);
  void replyError(const __FlashStringHelper* why);

  void printModeChange(uint32_t now, const char* modeName);
  void printEvent(uint32_t now, const __FlashStringHelper* name);
  void printMetric(uint32_t now, const __FlashStringHelper* name, uint32_t value);
  void printSos(uint32_t now, int16_t peakMilliG);

  void printTelemetry(const __FlashStringHelper* tag, uint32_t now, const char* modeName,
                      int16_t forwardMilliG, uint16_t distanceCm, uint16_t lightRaw,
                      bool night, uint8_t sensitivity);
}
