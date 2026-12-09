#include "Controller.h"
#include "Types.h"
#include "Matrix.h"
#include "Sensors.h"
#include "Outputs.h"
#include "Comms.h"
#include "Pattern.h"

namespace Controller {

namespace {

  using Mode = SystemMode;

  // ----- state -----
  Mode       mode = Mode::RIDING;
  TurnSignal turnSignal = TurnSignal::NONE;
  uint8_t    sensitivity = Config::SENSITIVITY_DEFAULT;

  uint32_t   turnStartedMs = 0;
  Joystick::Direction lastJoystickDirection = Joystick::Direction::CENTER;

  bool       brakeActive = false;
  uint32_t   brakeReleaseMs = 0;
  bool       brakeLatencyPending = false;
  uint32_t   brakeSampleUs = 0;

  float      forwardFilteredG = 0.0f;   // forward accel minus baseline, filtered
  float      forwardBaselineG = 0.0f;   // gravity share on the forward axis (tilt)
  float      baselineSum = 0.0f;
  uint8_t    baselineCount = 0;         // < BASELINE_CAL_SAMPLES = still calibrating
  uint32_t   brakeStartMs = 0;
  float      totalG = 1.0f;
  uint32_t   lastMotionMs = 0;

  uint32_t   countdownDeadlineMs = 0;
  uint8_t    lastCountdownSecond = 0xFF;
  int16_t    crashPeakMilliG = 0;

  uint8_t    imuFailStreak = 0;
  uint32_t   firstFailUs = 0;
  bool       imuRecovered = false;
  uint32_t   nextImuRetryMs = 0;

  uint16_t   distanceCm = Rangefinder::NO_ECHO;
  uint16_t   lightRaw = 0;
  bool       night = false;

  Util::Periodic imuTimer       = {Config::IMU_PERIOD_MS, 0};
  Util::Periodic rangeTimer     = {Config::RANGE_PERIOD_MS, 0};
  Util::Periodic joystickTimer  = {Config::JOYSTICK_PERIOD_MS, 0};
  Util::Periodic lcdTimer       = {Config::LCD_PERIOD_MS, 0};
  Util::Periodic telemetryTimer = {Config::TELEMETRY_PERIOD_MS, 0};

  // ----- helpers -----
  const char* modeName(Mode m) {
    switch (m) {
      case Mode::PARKED:          return "PARKED";
      case Mode::RIDING:          return "RIDING";
      case Mode::LEFT_TURN:       return "LEFT_TURN";
      case Mode::RIGHT_TURN:      return "RIGHT_TURN";
      case Mode::BRAKING:         return "BRAKING";
      case Mode::COUNTDOWN_CRASH: return "COUNTDOWN_CRASH";
      case Mode::SOS:             return "SOS";
      case Mode::MODE_SAFE:       return "MODE_SAFE";
    }
    return "?";
  }

  bool isRidingFamily(Mode m) {
    return m == Mode::RIDING || m == Mode::LEFT_TURN ||
           m == Mode::RIGHT_TURN || m == Mode::BRAKING;
  }

  bool usesImu(Mode m) { return isRidingFamily(m) || m == Mode::PARKED; }

  int16_t forwardMilliG() { return static_cast<int16_t>(lroundf(forwardFilteredG * 1000.0f)); }

  // ----- mode transitions -----
  void enterMode(Mode next, uint32_t now) {
    if (next == mode) return;
    mode = next;
    Comms::printModeChange(now, modeName(next));

    if (next == Mode::PARKED || next == Mode::MODE_SAFE) {
      brakeActive = false;
      turnSignal = TurnSignal::NONE;
    }
    if (next == Mode::COUNTDOWN_CRASH) {
      countdownDeadlineMs = now + Config::CRASH_COUNTDOWN_MS;
      lastCountdownSecond = 0xFF;
    }
    imuTimer.periodMs = (next == Mode::PARKED) ? Config::IMU_PERIOD_PARKED_MS
                                               : Config::IMU_PERIOD_MS;
    Lcd::setBacklight(next != Mode::PARKED);
  }

  void restartBaseline() {
    baselineSum = 0.0f;
    baselineCount = 0;
  }

  void resumeRiding(uint32_t now) {
    lastMotionMs = now;
    brakeActive = false;
    turnSignal = TurnSignal::NONE;
    forwardFilteredG = 0.0f;
    restartBaseline();                 // the bike may stand differently now
    enterMode(Mode::RIDING, now);
  }

  // RIDING / LEFT_TURN / RIGHT_TURN / BRAKING are derived from brake + signal.
  void refreshRidingMode(uint32_t now) {
    if (!isRidingFamily(mode)) return;
    Mode next = Mode::RIDING;
    if (brakeActive)                           next = Mode::BRAKING;
    else if (turnSignal == TurnSignal::LEFT)   next = Mode::LEFT_TURN;
    else if (turnSignal == TurnSignal::RIGHT)  next = Mode::RIGHT_TURN;
    enterMode(next, now);
  }

  void enterSafeMode(uint32_t now) {
    Comms::printMetric(now, F("SAFE_LATENCY_US"), micros() - firstFailUs);
    imuRecovered = false;
    nextImuRetryMs = now + Config::IMU_RETRY_PERIOD_MS;
    enterMode(Mode::MODE_SAFE, now);
  }

  void startCrashCountdown(uint32_t now) {
    crashPeakMilliG = static_cast<int16_t>(lroundf(totalG * 1000.0f));
    enterMode(Mode::COUNTDOWN_CRASH, now);
  }

  void triggerSos(uint32_t now) {
    enterMode(Mode::SOS, now);
    Comms::printSos(now, crashPeakMilliG);
  }

  // ----- sensing -----
  void analyzeRiding(uint32_t now, uint32_t sampleStartUs) {
    if (totalG >= Config::CRASH_THRESHOLD_G[sensitivity - 1]) {
      startCrashCountdown(now);
      return;
    }

    const float brakeThreshold = Config::BRAKE_THRESHOLD_G[sensitivity - 1];
    if (forwardFilteredG <= -brakeThreshold) {
      if (!brakeActive) {
        brakeActive = true;
        brakeStartMs = now;
        brakeLatencyPending = true;
        brakeSampleUs = sampleStartUs;
      }
      brakeReleaseMs = now + Config::BRAKE_HOLD_MS;
    } else if (brakeActive && Util::reached(now, brakeReleaseMs)) {
      brakeActive = false;
    }

    const bool moving = fabsf(totalG - 1.0f) > Config::MOTION_DEADBAND_G ||
                        fabsf(forwardFilteredG) > Config::MOTION_DEADBAND_G;
    if (moving) lastMotionMs = now;
    if (now - lastMotionMs >= Config::PARK_IDLE_TIMEOUT_MS) enterMode(Mode::PARKED, now);
  }

  void onImuFailure(uint32_t now, uint32_t sampleStartUs) {
    if (imuFailStreak == 0) firstFailUs = sampleStartUs;
    if (imuFailStreak < 255) imuFailStreak++;
    if (imuFailStreak >= Config::IMU_FAILS_BEFORE_SAFE) enterSafeMode(now);
  }

  void processImuSample(uint32_t now) {
    const uint32_t sampleStartUs = micros();
    Imu::Reading reading;
    if (!Imu::read(reading)) {
      onImuFailure(now, sampleStartUs);
      return;
    }
    imuFailStreak = 0;
    const float rawForwardG = Imu::forwardG(reading);
    totalG = Imu::magnitudeG(reading);

    // 1. Calibration: average the resting forward value (mounting tilt).
    if (baselineCount < Config::BASELINE_CAL_SAMPLES) {
      baselineSum += rawForwardG;
      if (++baselineCount == Config::BASELINE_CAL_SAMPLES) {
        forwardBaselineG = baselineSum / Config::BASELINE_CAL_SAMPLES;
        forwardFilteredG = 0.0f;
      }
      return;                                   // no decisions until calibrated
    }

    // 2. Slow tracking of slopes; frozen during a (short) braking so a long
    //    stop is not "learned away", released after BASELINE_FREEZE_MAX_MS.
    const bool freeze = brakeActive && (now - brakeStartMs < Config::BASELINE_FREEZE_MAX_MS);
    if (!freeze) {
      const float tracking = static_cast<float>(Config::IMU_PERIOD_MS) / Config::BASELINE_TAU_MS;
      forwardBaselineG += tracking * (rawForwardG - forwardBaselineG);
    }

    // 3. Only the dynamic part counts as acceleration / braking.
    forwardFilteredG += Config::ACCEL_FILTER_ALPHA *
                        ((rawForwardG - forwardBaselineG) - forwardFilteredG);

    if (mode == Mode::PARKED) {
      if (fabsf(totalG - 1.0f) > Config::PARKED_WAKE_G) resumeRiding(now);
    } else {
      analyzeRiding(now, sampleStartUs);
    }
  }

  void processEnvironment() {
    distanceCm = Rangefinder::readCm();
    lightRaw = AmbientLight::readRaw();
    night = AmbientLight::isNight(lightRaw, night);
  }

  // Latching turn signal: push to a side = on, push the same side again = off.
  void processJoystick(uint32_t now) {
    const Joystick::Direction direction = Joystick::read();
    if (direction != lastJoystickDirection) {
      if (direction != Joystick::Direction::CENTER) {
        const TurnSignal requested = (direction == Joystick::Direction::LEFT)
                                         ? TurnSignal::LEFT : TurnSignal::RIGHT;
        if (turnSignal == requested) {
          turnSignal = TurnSignal::NONE;
        } else {
          turnSignal = requested;
          turnStartedMs = now;
        }
      }
      lastJoystickDirection = direction;
    }
    if (turnSignal != TurnSignal::NONE && now - turnStartedMs >= Config::TURN_AUTO_CANCEL_MS) {
      turnSignal = TurnSignal::NONE;
    }
  }

  // ----- state services -----
  void serviceCountdown(uint32_t now) {
    if (Util::reached(now, countdownDeadlineMs)) {
      triggerSos(now);
      return;
    }
    const uint8_t secondsLeft = (countdownDeadlineMs - now + 999) / 1000;
    if (secondsLeft != lastCountdownSecond) {
      lastCountdownSecond = secondsLeft;
      Buzzer::beep(2200, 150);
    }
  }

  void serviceSafeMode(uint32_t now) {
    if (!Util::reached(now, nextImuRetryMs)) return;
    nextImuRetryMs = now + Config::IMU_RETRY_PERIOD_MS;

    Imu::Reading reading;
    const bool healthy = Imu::begin() && Imu::read(reading);
    if (healthy && !imuRecovered) Comms::printEvent(now, F("IMU_RECOVERED_SEND_RESET"));
    imuRecovered = healthy;
  }

  // ----- input handlers -----
  void handleCancelPress(uint32_t now, uint32_t pressTimeUs) {
    if (mode != Mode::COUNTDOWN_CRASH && mode != Mode::SOS) return;
    resumeRiding(now);
    Comms::printMetric(now, F("CANCEL_LATENCY_US"), micros() - pressTimeUs);
  }

  void printStatus(uint32_t now, const __FlashStringHelper* tag) {
    Comms::printTelemetry(tag, now, modeName(mode), forwardMilliG(),
                          distanceCm, lightRaw, night, sensitivity);
  }

  void handleCommand(const Comms::Command& command, uint32_t now) {
    using Type = Comms::CommandType;
    switch (command.type) {
      case Type::ARM:
        if (mode == Mode::PARKED)          { resumeRiding(now); Comms::replyOk(F("ARM")); }
        else if (isRidingFamily(mode))     { Comms::replyOk(F("ARM")); }
        else                               { Comms::replyError(F("BUSY")); }
        break;

      case Type::PARK:
        if (isRidingFamily(mode) || mode == Mode::PARKED) {
          enterMode(Mode::PARKED, now);
          Comms::replyOk(F("PARK"));
        } else {
          Comms::replyError(F("BUSY"));
        }
        break;

      case Type::SENS:
        sensitivity = command.argument;
        Comms::replyOk(F("SENS"));
        break;

      case Type::STATUS:
        printStatus(now, F("STS"));
        break;

      case Type::RESET:
        if (mode == Mode::MODE_SAFE) {
          if (imuRecovered) { resumeRiding(now); Comms::replyOk(F("RESET")); }
          else              { Comms::replyError(F("SENSOR_NOT_READY")); }
        } else if (mode == Mode::SOS) {
          resumeRiding(now);
          Comms::replyOk(F("RESET"));
        } else if (mode == Mode::COUNTDOWN_CRASH) {
          Comms::replyError(F("USE_CANCEL_BUTTON"));
        } else {
          resumeRiding(now);
          Comms::replyOk(F("RESET"));
        }
        break;

      case Type::DIAG: {
        // Raw readings straight from every input, for wiring checks.
        Imu::Reading r;
        const bool imuOk = Imu::read(r);
        Serial.print(F("DIAG,joyX="));   Serial.print(analogRead(Pin::JOYSTICK_X));
        Serial.print(F(",joyCenter="));  Serial.print(Joystick::centerValue());
        Serial.print(F(",distCm="));
        const uint16_t d = Rangefinder::readCm();
        if (d == Rangefinder::NO_ECHO) Serial.print(F("none")); else Serial.print(d);
        Serial.print(F(",light="));      Serial.print(analogRead(Pin::LIGHT_SENSOR));
        Serial.print(F(",button="));     Serial.print(digitalRead(Pin::CANCEL_BUTTON) == LOW ? F("PRESSED") : F("up"));
        if (imuOk) {
          Serial.print(F(",ax_mg="));    Serial.print(lroundf(r.xG * 1000.0f));
          Serial.print(F(",ay_mg="));    Serial.print(lroundf(r.yG * 1000.0f));
          Serial.print(F(",az_mg="));    Serial.println(lroundf(r.zG * 1000.0f));
        } else {
          Serial.println(F(",imu=FAIL"));
        }
        Buzzer::beep(1000, 300);        // audible buzzer check
        break;
      }

      case Type::INVALID:
        Comms::replyError(F("UNKNOWN_COMMAND"));
        break;
    }
  }

  // ----- output rendering -----
  void renderTailLight(uint32_t now) {
    const uint8_t arrowStep = (now / Config::ARROW_STEP_MS) % Pattern::ARROW_STEPS;
    const bool fastBlinkOn = ((now / Config::FAST_BLINK_HALF_MS) & 1U) == 0;
    const bool slowBlinkOn = ((now / Config::SLOW_BLINK_HALF_MS) & 1U) == 0;

    Frame frame = Pattern::blank();
    uint8_t brightness = night ? Config::NIGHT_DUTY_SUBSTEPS : Config::MATRIX_SUBSTEPS;

    switch (mode) {
      case Mode::PARKED:
        break;
      case Mode::RIDING:
        if (night) frame = Pattern::positionLight();
        break;
      case Mode::LEFT_TURN:
        frame = Pattern::arrow(false, arrowStep);
        break;
      case Mode::RIGHT_TURN:
        frame = Pattern::arrow(true, arrowStep);
        break;
      case Mode::BRAKING:
        brightness = Config::MATRIX_SUBSTEPS;           // brake light is always full power
        if (fastBlinkOn)                           frame = Pattern::filled();
        else if (turnSignal != TurnSignal::NONE)   frame = Pattern::arrow(turnSignal == TurnSignal::RIGHT, arrowStep);
        break;
      case Mode::COUNTDOWN_CRASH:
        brightness = Config::MATRIX_SUBSTEPS;
        if (fastBlinkOn) frame = Pattern::warningMark();
        break;
      case Mode::SOS:
        brightness = Config::MATRIX_SUBSTEPS;
        frame = slowBlinkOn ? Pattern::filled() : Pattern::warningMark();
        break;
      case Mode::MODE_SAFE:
        brightness = Config::MATRIX_SUBSTEPS;
        if (slowBlinkOn) frame = Pattern::filled();
        break;
    }
    Matrix::show(frame, brightness);

    // Brake reaction time: accelerometer sample start -> frame handed to the display.
    if (brakeLatencyPending) {
      if (mode == Mode::BRAKING) {
        Comms::printMetric(now, F("LAT_BRAKE_US"), micros() - brakeSampleUs);
      }
      brakeLatencyPending = false;
    }
  }

  void renderIndicatorLeds(uint32_t now) {
    const bool fastBlinkOn = ((now / Config::FAST_BLINK_HALF_MS) & 1U) == 0;
    digitalWrite(Pin::GREEN_LED, isRidingFamily(mode));
    const bool redOn = mode == Mode::MODE_SAFE || mode == Mode::SOS ||
                       (mode == Mode::COUNTDOWN_CRASH && fastBlinkOn);
    digitalWrite(Pin::RED_LED, redOn);
  }

  void renderLcd(uint32_t now) {
    char line0[17];
    char line1[17];

    switch (mode) {
      case Mode::COUNTDOWN_CRASH: {
        const uint8_t secondsLeft = (countdownDeadlineMs - now + 999) / 1000;
        snprintf(line0, sizeof(line0), "CRASH DETECTED!");
        snprintf(line1, sizeof(line1), "SOS %2us BTN=NO", secondsLeft);
        break;
      }
      case Mode::SOS:
        snprintf(line0, sizeof(line0), "SOS SENT");
        snprintf(line1, sizeof(line1), "BTN/RESET to end");
        break;
      case Mode::MODE_SAFE:
        snprintf(line0, sizeof(line0), "SENSOR FAULT");
        snprintf(line1, sizeof(line1), imuRecovered ? "Send RESET" : "SAFE MODE retry");
        break;
      case Mode::PARKED:
        snprintf(line0, sizeof(line0), "PARKED");
        snprintf(line1, sizeof(line1), "ARM or move");
        break;
      default:
        snprintf(line0, sizeof(line0), "%s", modeName(mode));
        if (distanceCm == Rangefinder::NO_ECHO) {
          snprintf(line1, sizeof(line1), "D:--- L:%4u %c", lightRaw, night ? 'N' : 'D');
        } else {
          snprintf(line1, sizeof(line1), "D:%3ucm L:%4u %c",
                   distanceCm, lightRaw, night ? 'N' : 'D');
        }
        break;
    }
    Lcd::showLine(0, line0);
    Lcd::showLine(1, line1);
  }

}  // namespace

// ----- public API -----
void begin() {
  pinMode(Pin::RED_LED, OUTPUT);
  pinMode(Pin::GREEN_LED, OUTPUT);

  I2cBus::begin();
  Imu::begin();
  Rangefinder::begin();
  Joystick::begin();
  CancelButton::begin();
  Lcd::begin();
  Matrix::begin();

  lastMotionMs = millis();
  restartBaseline();
  mode = Mode::RIDING;
  Serial.println(F("SafeRide ready. Commands: ARM, PARK, SENS 1-5, STATUS, RESET, DIAG"));
}

void update() {
  const uint32_t now = millis();

  // 1. Inputs from the outside world
  Comms::Command command;
  if (Comms::poll(command)) handleCommand(command, now);

  uint32_t cancelPressUs;
  if (CancelButton::consume(cancelPressUs)) handleCancelPress(now, cancelPressUs);

  // 2. Sensing and per-state services
  if (usesImu(mode) && imuTimer.due(now)) processImuSample(now);

  if (isRidingFamily(mode)) {
    if (joystickTimer.due(now)) processJoystick(now);
    if (rangeTimer.due(now))    processEnvironment();
    if (distanceCm != Rangefinder::NO_ECHO && distanceCm <= Config::PROXIMITY_WARN_CM) {
      Buzzer::proximityWarning(distanceCm, now);
    }
  } else if (mode == Mode::COUNTDOWN_CRASH) {
    serviceCountdown(now);
  } else if (mode == Mode::MODE_SAFE) {
    serviceSafeMode(now);
  }

  refreshRidingMode(now);

  // 3. Outputs
  renderTailLight(now);
  renderIndicatorLeds(now);
  if (lcdTimer.due(now)) renderLcd(now);
  if (telemetryTimer.due(now)) printStatus(now, F("TEL"));
}

}  // namespace Controller
