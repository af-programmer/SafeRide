#include "Comms.h"
#include "Sensors.h"      // Rangefinder::NO_ECHO
#include <ctype.h>

namespace Comms {

namespace {
  Command parse(const char* text) {
    if (strcmp(text, "ARM") == 0)    return Command{CommandType::ARM, 0};
    if (strcmp(text, "PARK") == 0)   return Command{CommandType::PARK, 0};
    if (strcmp(text, "STATUS") == 0) return Command{CommandType::STATUS, 0};
    if (strcmp(text, "RESET") == 0)  return Command{CommandType::RESET, 0};
    if (strcmp(text, "DIAG") == 0)   return Command{CommandType::DIAG, 0};
    if (strncmp(text, "SENS ", 5) == 0 && isdigit(text[5]) && text[6] == '\0') {
      const uint8_t level = text[5] - '0';
      if (level >= Config::SENSITIVITY_MIN && level <= Config::SENSITIVITY_MAX) {
        return Command{CommandType::SENS, level};
      }
    }
    return Command{CommandType::INVALID, 0};   // wrong command -> error reply
  }
}

void begin() { Serial.begin(Config::SERIAL_BAUD); }

bool poll(Command& command) {
  static char    buffer[Config::COMMAND_BUFFER_SIZE];
  static uint8_t length = 0;
  static bool    overflow = false;

  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      const bool hadInput = (length > 0) || overflow;
      buffer[length] = '\0';
      const bool tooLong = overflow;
      length = 0;
      overflow = false;
      if (!hadInput) continue;
      command = tooLong ? Command{CommandType::INVALID, 0} : parse(buffer);
      return true;
    }
    if (length < sizeof(buffer) - 1) buffer[length++] = static_cast<char>(toupper(c));
    else overflow = true;
  }
  return false;
}

void replyOk(const __FlashStringHelper* what)   { Serial.print(F("OK,"));  Serial.println(what); }
void replyError(const __FlashStringHelper* why) { Serial.print(F("ERR,")); Serial.println(why); }

void printModeChange(uint32_t now, const char* modeName) {
  Serial.print(F("EVT,")); Serial.print(now); Serial.print(F(",MODE,")); Serial.println(modeName);
}

void printEvent(uint32_t now, const __FlashStringHelper* name) {
  Serial.print(F("EVT,")); Serial.print(now); Serial.print(','); Serial.println(name);
}

void printMetric(uint32_t now, const __FlashStringHelper* name, uint32_t value) {
  Serial.print(F("EVT,")); Serial.print(now); Serial.print(',');
  Serial.print(name);      Serial.print(',');   Serial.println(value);
}

void printSos(uint32_t now, int16_t peakMilliG) {
  Serial.print(F("SOS,")); Serial.print(now);
  Serial.print(F(",CRASH_NOT_CANCELLED,peak_mg=")); Serial.println(peakMilliG);
}

void printTelemetry(const __FlashStringHelper* tag, uint32_t now, const char* modeName,
                    int16_t forwardMilliG, uint16_t distanceCm, uint16_t lightRaw,
                    bool night, uint8_t sensitivity) {
  Serial.print(tag);            Serial.print(',');
  Serial.print(now);            Serial.print(',');
  Serial.print(modeName);       Serial.print(',');
  Serial.print(forwardMilliG);  Serial.print(',');
  if (distanceCm == Rangefinder::NO_ECHO) Serial.print(F("none")); else Serial.print(distanceCm);
  Serial.print(',');
  Serial.print(lightRaw);       Serial.print(',');
  Serial.print(night ? F("NIGHT") : F("DAY")); Serial.print(',');
  Serial.println(sensitivity);
}

}  // namespace Comms
