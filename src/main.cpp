#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <AccelStepper.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <ctype.h>

#define USE_EYE_DISPLAY 0

namespace config {
// ---- Serial ----
constexpr uint32_t HOST_SERIAL_BAUD = 115200;

// ---- Stepper configuration (adjust to match wiring/mechanics) ----
// Pan driver (top TMC2209): STEP=GPIO6, DIR=GPIO7, EN=GPIO5
constexpr uint8_t PAN_STEP_PIN = 6;
constexpr uint8_t PAN_DIR_PIN = 7;
constexpr uint8_t PAN_EN_PIN = 5;
constexpr uint8_t PAN_UART_TX_PIN = 4;  // ESP32 -> driver (driver RX)
constexpr uint8_t PAN_UART_RX_PIN = 3;  // driver -> ESP32 (driver TX)

// Tilt driver (bottom TMC2209): STEP=GPIO17, DIR=GPIO18, EN=GPIO16
constexpr uint8_t TILT_STEP_PIN = 17;
constexpr uint8_t TILT_DIR_PIN = 18;
constexpr uint8_t TILT_EN_PIN = 16;
constexpr uint8_t TILT_UART_TX_PIN = 10;  // ESP32 -> driver (driver RX)
constexpr uint8_t TILT_UART_RX_PIN = 9;   // driver -> ESP32 (driver TX)

// Motion tuning
constexpr uint16_t PAN_MICROSTEPS = 32;
constexpr uint16_t TILT_MICROSTEPS = 32;
constexpr uint16_t STEPPER_STEPS_PER_REV = 200;
constexpr float PAN_GEAR_RATIO = 1.0f;   // update if gearing is used
constexpr float TILT_GEAR_RATIO = 1.0f;  // update if gearing is used
constexpr float PAN_MAX_DEG = 60.0f;
constexpr float TILT_MAX_DEG = 23.0f;
constexpr float PAN_MAX_SPEED_DPS = 120.0f;   // degrees per second
constexpr float PAN_ACCEL_DPS2 = 300.0f;      // degrees per second^2
constexpr float TILT_MAX_SPEED_DPS = 90.0f;
constexpr float TILT_ACCEL_DPS2 = 250.0f;
constexpr int PAN_STEPPER_DIR_SIGN = 1;   // positive pan steps move right
constexpr int TILT_STEPPER_DIR_SIGN = 1;

// ---- GC9A01 eye displays ----
constexpr uint8_t EYE_LEFT_DC_PIN = 6;
constexpr uint8_t EYE_LEFT_CS_PIN = 7;
constexpr uint8_t EYE_LEFT_RST_PIN = 8;

constexpr uint8_t EYE_RIGHT_DC_PIN = 3;
constexpr uint8_t EYE_RIGHT_CS_PIN = 4;
constexpr uint8_t EYE_RIGHT_RST_PIN = 5;

constexpr uint8_t EYE_SCK_PIN = 36;   // VSPI SCK (default for ESP32-S3)
constexpr uint8_t EYE_MOSI_PIN = 35;  // VSPI MOSI
constexpr int8_t EYE_MISO_PIN = -1;   // unused
constexpr uint32_t EYE_SPI_FREQ_HZ = 40000000;

constexpr uint16_t EYE_BG_COLOR = 0x0000;      // black background
constexpr uint16_t EYE_SCLERA_COLOR = 0xFFFF;  // white
constexpr uint16_t EYE_IRIS_COLOR = 0x7BEF;    // gray
constexpr uint16_t EYE_PUPIL_COLOR = 0x0000;   // black
constexpr uint16_t EYE_HIGHLIGHT_COLOR = 0xFFFF;  // highlight

constexpr float EYE_MAX_DEG = 30.0f;

// ---- Jaw servo ----
constexpr uint8_t JAW_SERVO_PIN = 38;
constexpr uint16_t JAW_SERVO_MIN_US = 500;
constexpr uint16_t JAW_SERVO_MAX_US = 2400;
constexpr float JAW_CLOSED_DEG = 10.0f;
constexpr float JAW_OPEN_DEG = 70.0f;
constexpr uint32_t JAW_SPEECH_HOLD_MS = 1400;

// ---- Command handling ----
constexpr uint32_t COMMAND_TIMEOUT_MS = 200;
constexpr float EYE_SMOOTHING = 0.20f;
constexpr float HEAD_SMOOTHING = 0.10f;
constexpr float HEAD_EYE_THRESHOLD_DEG = 12.0f;
constexpr size_t COMMAND_QUEUE_DEPTH = 10;

// ---- Quick test utility ----
constexpr uint32_t QUICKTEST_DURATION_MS = 20000;
constexpr uint32_t QUICKTEST_SWEEP_MS = 4000;
constexpr float QUICKTEST_PAN_SWING = 0.7f * PAN_MAX_DEG;
constexpr float QUICKTEST_TILT_SWING = 0.8f * TILT_MAX_DEG;

// ---- General ----
constexpr uint32_t CONTROL_LOOP_DELAY_MS = 5;
#ifdef LED_BUILTIN
constexpr uint8_t STATUS_LED_PIN = LED_BUILTIN;
#else
constexpr uint8_t STATUS_LED_PIN = 2;
#endif
constexpr uint32_t SERIAL_TEST_BLINK_INTERVAL_MS = 500;
}  // namespace config

enum class CommandType : uint8_t {
  Track,
  Stop,
  Home,
  QuickTest
};

enum class MouthAction : uint8_t {
  None,
  Open,
  Close,
  Speech
};

struct ControlMessage {
  CommandType type{CommandType::Track};
  float eyeX{-0.0f};   // normalized -100..100
  float eyeY{-0.0f};   // normalized -100..100
  float headX{-0.0f};  // normalized -100..100
  float headY{-0.0f};  // normalized -100..100
  bool hasEyeTarget{false};
  bool hasHeadOverride{false};
  bool hasStepperTargets{false};
  long panStepperSteps{0};
  long tiltStepperSteps{0};
  const char *ackLabel{"track"};
  MouthAction mouth{MouthAction::None};
  uint8_t audioClip{0};
};

QueueHandle_t g_commandQueue{};
volatile bool g_serialTestBlinkEnabled = false;

AccelStepper panStepper(AccelStepper::DRIVER, config::PAN_STEP_PIN, config::PAN_DIR_PIN);
AccelStepper tiltStepper(AccelStepper::DRIVER, config::TILT_STEP_PIN, config::TILT_DIR_PIN);

#if USE_EYE_DISPLAY
Adafruit_GC9A01A eyeLeftGfx(&SPI,
                            config::EYE_LEFT_DC_PIN,
                            config::EYE_LEFT_CS_PIN,
                            config::EYE_LEFT_RST_PIN);
Adafruit_GC9A01A eyeRightGfx(&SPI,
                             config::EYE_RIGHT_DC_PIN,
                             config::EYE_RIGHT_CS_PIN,
                             config::EYE_RIGHT_RST_PIN);

class EyeDisplay {
 public:
  EyeDisplay(Adafruit_GC9A01A *gfx, uint16_t bg, uint16_t sclera, uint16_t iris, uint16_t pupil, uint16_t highlight)
      : gfx_(gfx),
        bgColor_(bg),
        scleraColor_(sclera),
        irisColor_(iris),
        pupilColor_(pupil),
        highlightColor_(highlight) {}

  void begin() {
    if (!gfx_) {
      return;
    }
    gfx_->begin(config::EYE_SPI_FREQ_HZ);
    gfx_->fillScreen(bgColor_);
    centerX_ = gfx_->width() / 2;
    centerY_ = gfx_->height() / 2;
    scleraRadius_ = min(centerX_, centerY_) - 6;
    irisRadius_ = scleraRadius_ - 22;
    pupilRadius_ = irisRadius_ / 2;
    highlightRadius_ = max<uint16_t>(4, pupilRadius_ / 4);
    maxOffset_ = scleraRadius_ - pupilRadius_ - 6;
    render(0, 0);
  }

  void update(float normalizedX, float normalizedY, bool forceRedraw = false) {
    normalizedX = constrain(normalizedX, -100.0f, 100.0f);
    normalizedY = constrain(normalizedY, -100.0f, 100.0f);

    const float targetX = (normalizedX / 100.0f) * maxOffset_;
    const float targetY = (normalizedY / 100.0f) * maxOffset_;

    currentX_ += (targetX - currentX_) * config::EYE_SMOOTHING;
    currentY_ += (targetY - currentY_) * config::EYE_SMOOTHING;

    if (forceRedraw || fabsf(currentX_ - lastRenderX_) > 0.5f || fabsf(currentY_ - lastRenderY_) > 0.5f) {
      render(currentX_, currentY_);
      lastRenderX_ = currentX_;
      lastRenderY_ = currentY_;
    }
  }

 private:
  void render(float offsetX, float offsetY) {
    if (!gfx_) {
      return;
    }
    gfx_->fillScreen(bgColor_);
    gfx_->fillCircle(centerX_, centerY_, scleraRadius_, scleraColor_);
    gfx_->fillCircle(centerX_, centerY_, irisRadius_, irisColor_);
    gfx_->fillCircle(centerX_ + offsetX, centerY_ + offsetY, pupilRadius_, pupilColor_);
    gfx_->fillCircle(centerX_ + offsetX - highlightRadius_, centerY_ + offsetY - highlightRadius_, highlightRadius_, highlightColor_);
  }

  Adafruit_GC9A01A *gfx_;
  uint16_t bgColor_;
  uint16_t scleraColor_;
  uint16_t irisColor_;
  uint16_t pupilColor_;
  uint16_t highlightColor_;

  int16_t centerX_{120};
  int16_t centerY_{120};
  uint16_t scleraRadius_{100};
  uint16_t irisRadius_{76};
  uint16_t pupilRadius_{32};
  uint16_t highlightRadius_{8};
  float maxOffset_{40.0f};
  float currentX_{0.0f};
  float currentY_{0.0f};
  float lastRenderX_{999.0f};
  float lastRenderY_{999.0f};
};

EyeDisplay eyeLeft(&eyeLeftGfx,
                   config::EYE_BG_COLOR,
                   config::EYE_SCLERA_COLOR,
                   config::EYE_IRIS_COLOR,
                   config::EYE_PUPIL_COLOR,
                   config::EYE_HIGHLIGHT_COLOR);
EyeDisplay eyeRight(&eyeRightGfx,
                    config::EYE_BG_COLOR,
                    config::EYE_SCLERA_COLOR,
                    config::EYE_IRIS_COLOR,
                    config::EYE_PUPIL_COLOR,
                    config::EYE_HIGHLIGHT_COLOR);
#endif

class JawController {
 public:
  void begin(uint8_t servoPin) {
    servo_.setPeriodHertz(50);
    servo_.attach(servoPin, config::JAW_SERVO_MIN_US, config::JAW_SERVO_MAX_US);
    currentAngle_ = targetAngle_ = config::JAW_CLOSED_DEG;
    servo_.write(currentAngle_);
  }

  void request(MouthAction action, uint32_t now) {
    switch (action) {
      case MouthAction::Open:
        targetAngle_ = config::JAW_OPEN_DEG;
        holdUntil_ = 0;
        break;
      case MouthAction::Close:
        targetAngle_ = config::JAW_CLOSED_DEG;
        holdUntil_ = 0;
        break;
      case MouthAction::Speech:
        targetAngle_ = config::JAW_OPEN_DEG;
        holdUntil_ = now + config::JAW_SPEECH_HOLD_MS;
        break;
      case MouthAction::None:
      default:
        break;
    }
  }

  void update(uint32_t now) {
    if (holdUntil_ != 0 && now > holdUntil_) {
      targetAngle_ = config::JAW_CLOSED_DEG;
      holdUntil_ = 0;
    }
    currentAngle_ += (targetAngle_ - currentAngle_) * 0.25f;
    servo_.write(currentAngle_);
  }

 private:
  Servo servo_;
  float currentAngle_{config::JAW_CLOSED_DEG};
  float targetAngle_{config::JAW_CLOSED_DEG};
  uint32_t holdUntil_{0};
};

JawController jawController;

float stepsPerDegree(float gearRatio, uint16_t microsteps) {
  const float stepsPerRev = static_cast<float>(config::STEPPER_STEPS_PER_REV) * static_cast<float>(microsteps) * gearRatio;
  return stepsPerRev / 360.0f;
}

float degreesPerSecondToSteps(float dps, float stepsPerDeg) {
  return dps * stepsPerDeg;
}

void configureSteppers() {
  panStepper.setEnablePin(config::PAN_EN_PIN);
  panStepper.setPinsInverted(false, false, true);  // invert enable high
  tiltStepper.setEnablePin(config::TILT_EN_PIN);
  tiltStepper.setPinsInverted(false, false, true);

  // Ensure the unused TMC2209 UART lines are driven to known states until we add smart-driver control.
  pinMode(config::PAN_UART_TX_PIN, OUTPUT);
  digitalWrite(config::PAN_UART_TX_PIN, HIGH);
  pinMode(config::PAN_UART_RX_PIN, INPUT_PULLUP);
  pinMode(config::TILT_UART_TX_PIN, OUTPUT);
  digitalWrite(config::TILT_UART_TX_PIN, HIGH);
  pinMode(config::TILT_UART_RX_PIN, INPUT_PULLUP);

  const float panStepsPerDeg = stepsPerDegree(config::PAN_GEAR_RATIO, config::PAN_MICROSTEPS);
  const float tiltStepsPerDeg = stepsPerDegree(config::TILT_GEAR_RATIO, config::TILT_MICROSTEPS);

  panStepper.setMaxSpeed(degreesPerSecondToSteps(config::PAN_MAX_SPEED_DPS, panStepsPerDeg));
  panStepper.setAcceleration(degreesPerSecondToSteps(config::PAN_ACCEL_DPS2, panStepsPerDeg));
  tiltStepper.setMaxSpeed(degreesPerSecondToSteps(config::TILT_MAX_SPEED_DPS, tiltStepsPerDeg));
  tiltStepper.setAcceleration(degreesPerSecondToSteps(config::TILT_ACCEL_DPS2, tiltStepsPerDeg));

  panStepper.enableOutputs();
  tiltStepper.enableOutputs();
}

void sendAck(const char *status, const char *cmd) {
  JsonDocument doc;
  doc["status"] = status;
  doc["cmd"] = cmd;
  serializeJson(doc, Serial);
  Serial.println();
}

void sendError(const char *message) {
  JsonDocument doc;
  doc["status"] = "error";
  doc["reason"] = message;
  serializeJson(doc, Serial);
  Serial.println();
}

void sendWarning(const char *message) {
  JsonDocument doc;
  doc["status"] = "warn";
  doc["reason"] = message;
  serializeJson(doc, Serial);
  Serial.println();
}

void sendSerialTestAck() {
  Serial.write('A');
  Serial.flush();
}

void sendTrackAckDetailed(const ControlMessage &message) {
  JsonDocument doc;
  doc["status"] = "ok";
  doc["cmd"] = message.ackLabel ? message.ackLabel : "track";
  if (message.hasEyeTarget) {
    JsonObject eye = doc.createNestedObject("eye");
    eye["x"] = message.eyeX;
    eye["y"] = message.eyeY;
  }
  if (message.hasHeadOverride) {
    JsonObject head = doc.createNestedObject("head");
    head["x"] = message.headX;
    head["y"] = message.headY;
  }
  if (message.hasStepperTargets) {
    JsonObject steps = doc.createNestedObject("steps");
    steps["pan"] = message.panStepperSteps;
    steps["tilt"] = message.tiltStepperSteps;
  }
  serializeJson(doc, Serial);
  Serial.println();
}

bool enqueueCommand(const ControlMessage &message) {
  if (xQueueSend(g_commandQueue, &message, pdMS_TO_TICKS(2)) == pdPASS) {
    return true;
  }
  ControlMessage dropped;
  if (xQueueReceive(g_commandQueue, &dropped, 0) == pdPASS) {
    if (xQueueSend(g_commandQueue, &message, pdMS_TO_TICKS(2)) == pdPASS) {
      sendWarning("command_overrun_dropped_oldest");
      return true;
    }
  }
  sendError("command_queue_full");
  return false;
}

void handleSerialTestCommand(bool enableBlink) {
  g_serialTestBlinkEnabled = enableBlink;
  sendSerialTestAck();
}

void performHoming() {
  // TODO: connect limit switches (or Hall sensors) and implement a proper homing sequence.
  panStepper.stop();
  tiltStepper.stop();
  panStepper.setCurrentPosition(0);
  tiltStepper.setCurrentPosition(0);
}

float parseNormalizedToken(const char *token) {
  if (!token) {
    return 0.0f;
  }
  return constrain(atof(token), -1.0f, 1.0f) * 100.0f;
}

float stepsToNormalizedPercent(long steps, float stepsPerDeg, float maxDegrees) {
  const float degrees = static_cast<float>(steps) / stepsPerDeg;
  const float percent = degrees / maxDegrees * 100.0f;
  return constrain(percent, -100.0f, 100.0f);
}

MouthAction parseMouthAction(const JsonVariant &mouthVariant) {
  if (mouthVariant.is<const char *>()) {
    const char *value = mouthVariant.as<const char *>();
    if (strcasecmp(value, "open") == 0) {
      return MouthAction::Open;
    }
    if (strcasecmp(value, "close") == 0 || strcasecmp(value, "idle") == 0) {
      return MouthAction::Close;
    }
    if (strcasecmp(value, "speech") == 0 || strcasecmp(value, "talk") == 0) {
      return MouthAction::Speech;
    }
  } else if (mouthVariant.is<bool>()) {
    return mouthVariant.as<bool>() ? MouthAction::Open : MouthAction::Close;
  }
  return MouthAction::None;
}

bool parseRaspberryCommand(char *line, ControlMessage &message) {
  // Trim leading whitespace.
  while (*line != '\0' && isspace(static_cast<unsigned char>(*line))) {
    ++line;
  }
  // Trim trailing whitespace.
  char *end = line + strlen(line);
  while (end > line && isspace(static_cast<unsigned char>(*(end - 1)))) {
    *(--end) = '\0';
  }
  if (*line == '\0') {
    return false;
  }

  char *savePtr = nullptr;
  char *command = strtok_r(line, ",", &savePtr);
  if (!command) {
    return false;
  }

  if (strcasecmp(command, "TRACK") == 0) {
    char *panToken = strtok_r(nullptr, ",", &savePtr);
    char *tiltToken = strtok_r(nullptr, ",", &savePtr);
    if (!panToken || !tiltToken) {
      return false;
    }
    const float panNorm = parseNormalizedToken(panToken);
    const float tiltNorm = parseNormalizedToken(tiltToken);

    message.type = CommandType::Track;
    message.eyeX = panNorm;
    message.eyeY = tiltNorm;
    message.headX = panNorm;
    message.headY = tiltNorm;
    message.hasEyeTarget = true;
    message.hasHeadOverride = true;
    message.ackLabel = "track";
    message.mouth = MouthAction::None;
    return true;
  }

  if (strcasecmp(command, "EYE") == 0) {
    char *panToken = strtok_r(nullptr, ",", &savePtr);
    char *tiltToken = strtok_r(nullptr, ",", &savePtr);
    if (!panToken || !tiltToken) {
      return false;
    }
    const float panNorm = parseNormalizedToken(panToken);
    const float tiltNorm = parseNormalizedToken(tiltToken);

    message.type = CommandType::Track;
    message.eyeX = panNorm;
    message.eyeY = tiltNorm;
    message.hasEyeTarget = true;
    message.hasHeadOverride = false;
    message.ackLabel = "eye";
    message.mouth = MouthAction::None;
    return true;
  }

  if (strcasecmp(command, "HEAD") == 0) {
    char *panToken = strtok_r(nullptr, ",", &savePtr);
    char *tiltToken = strtok_r(nullptr, ",", &savePtr);
    if (!panToken || !tiltToken) {
      return false;
    }
    const float panNorm = parseNormalizedToken(panToken);
    const float tiltNorm = parseNormalizedToken(tiltToken);

    message.type = CommandType::Track;
    message.eyeX = panNorm;
    message.eyeY = tiltNorm;
    message.headX = panNorm;
    message.headY = tiltNorm;
    message.hasEyeTarget = true;
    message.hasHeadOverride = true;
    message.ackLabel = "head";
    message.mouth = MouthAction::None;
    return true;
  }

  if (strcasecmp(command, "STEPS") == 0) {
    char *panToken = strtok_r(nullptr, ",", &savePtr);
    char *tiltToken = strtok_r(nullptr, ",", &savePtr);
    if (!panToken || !tiltToken) {
      return false;
    }
    const long panSteps = strtol(panToken, nullptr, 10);
    const long tiltSteps = strtol(tiltToken, nullptr, 10);

    const float panStepsPerDeg = stepsPerDegree(config::PAN_GEAR_RATIO, config::PAN_MICROSTEPS);
    const float tiltStepsPerDeg = stepsPerDegree(config::TILT_GEAR_RATIO, config::TILT_MICROSTEPS);

    const float panNorm = stepsToNormalizedPercent(panSteps, panStepsPerDeg, config::PAN_MAX_DEG);
    const float tiltNorm = stepsToNormalizedPercent(tiltSteps, tiltStepsPerDeg, config::TILT_MAX_DEG);

    message.type = CommandType::Track;
    message.eyeX = panNorm;
    message.eyeY = tiltNorm;
    message.headX = panNorm;
    message.headY = tiltNorm;
    message.hasEyeTarget = true;
    message.hasHeadOverride = true;
    message.hasStepperTargets = true;
    message.panStepperSteps = panSteps;
    message.tiltStepperSteps = tiltSteps;
    message.ackLabel = "steps";
    message.mouth = MouthAction::None;
    return true;
  }

  if (strcasecmp(command, "NOFACE") == 0) {
    message.type = CommandType::Track;
    message.eyeX = 0.0f;
    message.eyeY = 0.0f;
    message.headX = 0.0f;
    message.headY = 0.0f;
    message.hasEyeTarget = true;
    message.hasHeadOverride = true;
    message.ackLabel = "noface";
    message.mouth = MouthAction::Close;
    return true;
  }

  if (strcasecmp(command, "STOP") == 0) {
    message.type = CommandType::Stop;
    message.mouth = MouthAction::Close;
    return true;
  }

  if (strcasecmp(command, "HOME") == 0) {
    message.type = CommandType::Home;
    message.mouth = MouthAction::Close;
    return true;
  }

  if (strcasecmp(command, "QUICKTEST") == 0) {
    message.type = CommandType::QuickTest;
    message.mouth = MouthAction::Close;
    return true;
  }

  return false;
}

void serialTask(void *param) {
  constexpr size_t BUFFER_SIZE = 512;
  static char buffer[BUFFER_SIZE];
  size_t index = 0;

  for (;;) {
    while (Serial.available() > 0) {
      const char c = static_cast<char>(Serial.read());
      if (index == 0 && (c == '1' || c == '0')) {
        handleSerialTestCommand(c == '1');
        continue;
      }
      if (c == '\n' || c == '\r') {
        if (index == 0) {
          continue;
        }
        buffer[index] = '\0';
        index = 0;

        ControlMessage message;
        bool parsed = false;
        char *line = buffer;

        while (*line != '\0' && isspace(static_cast<unsigned char>(*line))) {
          ++line;
        }

        if (*line == '{') {
          JsonDocument doc;
          DeserializationError err = deserializeJson(doc, line);
          if (err) {
            sendError("json_parse_failed");
            continue;
          }

          const char *cmd = doc["cmd"] | "track";
          if (strcasecmp(cmd, "track") == 0) {
            message.type = CommandType::Track;
            message.ackLabel = "track";
            JsonVariantConst eyeVariant = doc["eye"];
            if (!eyeVariant.isNull()) {
              message.eyeX = eyeVariant["x"] | 0.0f;
              message.eyeY = eyeVariant["y"] | 0.0f;
              message.hasEyeTarget = true;
            }

            JsonVariantConst headVariant = doc["head"];
            if (!headVariant.isNull()) {
              message.headX = headVariant["x"] | 0.0f;
              message.headY = headVariant["y"] | 0.0f;
              message.hasHeadOverride = true;
            } else {
              message.hasHeadOverride = false;
            }

            JsonVariant mouthVariant = doc["mouth"];
            if (!mouthVariant.isNull()) {
              message.mouth = parseMouthAction(mouthVariant);
            }

            JsonVariantConst audioVariant = doc["audio"];
            if (audioVariant.is<uint8_t>()) {
              message.audioClip = audioVariant.as<uint8_t>();
            }
            parsed = true;
          } else if (strcasecmp(cmd, "head") == 0) {
            message.type = CommandType::Track;
            message.ackLabel = "head";
            JsonVariantConst headVariant = doc["head"];
            if (!headVariant.isNull()) {
              message.headX = headVariant["x"] | 0.0f;
              message.headY = headVariant["y"] | 0.0f;
            } else {
              message.headX = doc["x"] | 0.0f;
              message.headY = doc["y"] | 0.0f;
            }
            JsonVariantConst eyeVariant = doc["eye"];
            if (!eyeVariant.isNull()) {
              message.eyeX = eyeVariant["x"] | message.headX;
              message.eyeY = eyeVariant["y"] | message.headY;
            } else {
              message.eyeX = message.headX;
              message.eyeY = message.headY;
            }
            message.hasHeadOverride = true;
            message.hasEyeTarget = true;
            parsed = true;
          } else if (strcasecmp(cmd, "steps") == 0) {
            message.type = CommandType::Track;
            message.ackLabel = "steps";
            JsonVariantConst stepsVariant = doc["steps"];
            long panSteps = 0;
            long tiltSteps = 0;
            if (!stepsVariant.isNull()) {
              panSteps = stepsVariant["pan"] | 0L;
              tiltSteps = stepsVariant["tilt"] | 0L;
            } else {
              panSteps = doc["pan"] | 0L;
              tiltSteps = doc["tilt"] | 0L;
            }
            const float panStepsPerDeg = stepsPerDegree(config::PAN_GEAR_RATIO, config::PAN_MICROSTEPS);
            const float tiltStepsPerDeg = stepsPerDegree(config::TILT_GEAR_RATIO, config::TILT_MICROSTEPS);
            message.eyeX = stepsToNormalizedPercent(panSteps, panStepsPerDeg, config::PAN_MAX_DEG);
            message.eyeY = stepsToNormalizedPercent(tiltSteps, tiltStepsPerDeg, config::TILT_MAX_DEG);
            message.headX = message.eyeX;
            message.headY = message.eyeY;
            message.hasEyeTarget = true;
            message.hasHeadOverride = true;
            message.hasStepperTargets = true;
            message.panStepperSteps = panSteps;
            message.tiltStepperSteps = tiltSteps;
            parsed = true;
          } else if (strcasecmp(cmd, "eye") == 0) {
            message.type = CommandType::Track;
            message.ackLabel = "eye";
            JsonVariantConst eyeVariant = doc["eye"];
            if (!eyeVariant.isNull()) {
              message.eyeX = eyeVariant["x"] | 0.0f;
              message.eyeY = eyeVariant["y"] | 0.0f;
            } else {
              message.eyeX = doc["x"] | 0.0f;
              message.eyeY = doc["y"] | 0.0f;
            }
            message.hasEyeTarget = true;
            message.hasHeadOverride = false;
            parsed = true;
          } else if (strcasecmp(cmd, "stop") == 0) {
            message.type = CommandType::Stop;
            parsed = true;
          } else if (strcasecmp(cmd, "home") == 0) {
            message.type = CommandType::Home;
            parsed = true;
          } else if (strcasecmp(cmd, "quicktest") == 0) {
            message.type = CommandType::QuickTest;
            parsed = true;
          } else {
            sendError("unknown_command");
            continue;
          }
        } else {
          if (!parseRaspberryCommand(line, message)) {
            sendError("unknown_command");
            continue;
          }
          parsed = true;
        }

        if (!parsed) {
          continue;
        }

        enqueueCommand(message);
      } else {
        if (index < BUFFER_SIZE - 1) {
          buffer[index++] = c;
        } else {
          index = 0;
          sendError("command_too_long");
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void serialTestBlinkTask(void *param) {
  (void)param;
  pinMode(config::STATUS_LED_PIN, OUTPUT);
  bool ledOn = false;
  for (;;) {
    if (g_serialTestBlinkEnabled) {
      ledOn = !ledOn;
      digitalWrite(config::STATUS_LED_PIN, ledOn ? HIGH : LOW);
      vTaskDelay(pdMS_TO_TICKS(config::SERIAL_TEST_BLINK_INTERVAL_MS));
    } else {
      if (ledOn) {
        digitalWrite(config::STATUS_LED_PIN, LOW);
        ledOn = false;
      }
      vTaskDelay(pdMS_TO_TICKS(50));
    }
  }
}

float clampNormalized(float value) {
  return constrain(value, -100.0f, 100.0f);
}

float normalizedToDegrees(float value, float maxDegrees) {
  return clampNormalized(value) / 100.0f * maxDegrees;
}

class HeadController {
 public:
  void updateTargets(const ControlMessage &msg) {
    if (msg.hasHeadOverride) {
      headTargetDegX_ = normalizedToDegrees(msg.headX, config::PAN_MAX_DEG);
      headTargetDegY_ = normalizedToDegrees(msg.headY, config::TILT_MAX_DEG);
      overrideActive_ = true;
    } else {
      eyeRequestedDegX_ = normalizedToDegrees(msg.eyeX, config::EYE_MAX_DEG);
      eyeRequestedDegY_ = normalizedToDegrees(msg.eyeY, config::EYE_MAX_DEG);
      if (fabsf(eyeRequestedDegX_) > config::HEAD_EYE_THRESHOLD_DEG || fabsf(eyeRequestedDegY_) > config::HEAD_EYE_THRESHOLD_DEG) {
        overrideActive_ = false;
      }
    }
  }

  void tick(uint32_t nowMs) {
    (void)nowMs;
    if (!overrideActive_) {
      headTargetDegX_ += (eyeRequestedDegX_ - headTargetDegX_) * config::HEAD_SMOOTHING;
      headTargetDegY_ += (eyeRequestedDegY_ - headTargetDegY_) * config::HEAD_SMOOTHING;
    }

    headTargetDegX_ = constrain(headTargetDegX_, -config::PAN_MAX_DEG, config::PAN_MAX_DEG);
    headTargetDegY_ = constrain(headTargetDegY_, -config::TILT_MAX_DEG, config::TILT_MAX_DEG);

    const float panStepsPerDeg = stepsPerDegree(config::PAN_GEAR_RATIO, config::PAN_MICROSTEPS);
    const float tiltStepsPerDeg = stepsPerDegree(config::TILT_GEAR_RATIO, config::TILT_MICROSTEPS);

    const long panSteps = lroundf(headTargetDegX_ * panStepsPerDeg);
    const long tiltSteps = lroundf(headTargetDegY_ * tiltStepsPerDeg);

    panStepper.moveTo(panSteps * config::PAN_STEPPER_DIR_SIGN);
    tiltStepper.moveTo(tiltSteps * config::TILT_STEPPER_DIR_SIGN);
  }

  void recenter() {
    overrideActive_ = false;
    headTargetDegX_ = 0.0f;
    headTargetDegY_ = 0.0f;
    eyeRequestedDegX_ = 0.0f;
    eyeRequestedDegY_ = 0.0f;
  }

  void setAbsoluteTargets(float degX, float degY) {
    headTargetDegX_ = constrain(degX, -config::PAN_MAX_DEG, config::PAN_MAX_DEG);
    headTargetDegY_ = constrain(degY, -config::TILT_MAX_DEG, config::TILT_MAX_DEG);
    eyeRequestedDegX_ = headTargetDegX_;
    eyeRequestedDegY_ = headTargetDegY_;
    overrideActive_ = true;
  }

 private:
  float headTargetDegX_{0.0f};
  float headTargetDegY_{0.0f};
  float eyeRequestedDegX_{0.0f};
  float eyeRequestedDegY_{0.0f};
  bool overrideActive_{false};
};

HeadController headController;

void controlTask(void *param) {
  ControlMessage message;
  uint32_t lastCommandTimestamp = millis();
  float eyeTargetX = 0.0f;
  float eyeTargetY = 0.0f;
  bool quicktestActive = false;
  uint32_t quicktestStartMs = 0;

  const float panStepsPerDeg = stepsPerDegree(config::PAN_GEAR_RATIO, config::PAN_MICROSTEPS);
  const float tiltStepsPerDeg = stepsPerDegree(config::TILT_GEAR_RATIO, config::TILT_MICROSTEPS);

  for (;;) {
    if (xQueueReceive(g_commandQueue, &message, pdMS_TO_TICKS(config::CONTROL_LOOP_DELAY_MS)) == pdPASS) {
      const uint32_t commandTime = millis();
      lastCommandTimestamp = commandTime;
      if (quicktestActive && message.type != CommandType::QuickTest) {
        quicktestActive = false;
        headController.recenter();
      }
      switch (message.type) {
        case CommandType::Track: {
          if (message.hasStepperTargets) {
            panStepper.moveTo(message.panStepperSteps * config::PAN_STEPPER_DIR_SIGN);
            tiltStepper.moveTo(message.tiltStepperSteps * config::TILT_STEPPER_DIR_SIGN);
            const float panDeg = static_cast<float>(message.panStepperSteps) / panStepsPerDeg;
            const float tiltDeg = static_cast<float>(message.tiltStepperSteps) / tiltStepsPerDeg;
            eyeTargetX = clampNormalized(panDeg / config::PAN_MAX_DEG * 100.0f);
            eyeTargetY = clampNormalized(tiltDeg / config::TILT_MAX_DEG * 100.0f);
            headController.setAbsoluteTargets(panDeg, tiltDeg);
          } else {
            if (message.hasEyeTarget) {
              eyeTargetX = message.eyeX;
              eyeTargetY = message.eyeY;
            }
            if (message.hasEyeTarget || message.hasHeadOverride) {
              headController.updateTargets(message);
            }
          }
          if (message.mouth != MouthAction::None) {
              jawController.request(message.mouth, commandTime);
          }
          sendTrackAckDetailed(message);
          break;
        }
        case CommandType::Stop:
          eyeTargetX = 0.0f;
          eyeTargetY = 0.0f;
          headController.recenter();
          panStepper.stop();
          tiltStepper.stop();
          jawController.request(MouthAction::Close, commandTime);
          sendAck("ok", "stop");
          break;
        case CommandType::Home:
          performHoming();
          headController.recenter();
          sendAck("ok", "home");
          break;
        case CommandType::QuickTest:
          quicktestActive = true;
          quicktestStartMs = commandTime;
          eyeTargetX = 0.0f;
          eyeTargetY = 0.0f;
          headController.recenter();
          jawController.request(MouthAction::Close, commandTime);
          sendAck("ok", "quicktest");
          break;
      }
    }

    const uint32_t now = millis();
    if (!quicktestActive && now - lastCommandTimestamp > config::COMMAND_TIMEOUT_MS) {
      eyeTargetX = 0.0f;
      eyeTargetY = 0.0f;
      headController.recenter();
      jawController.request(MouthAction::Close, now);
    }

    if (quicktestActive) {
      uint32_t elapsed = now - quicktestStartMs;
      if (elapsed >= config::QUICKTEST_DURATION_MS) {
        quicktestActive = false;
        headController.recenter();
        sendAck("complete", "quicktest");
      } else {
        const float phase =
            fmodf(static_cast<float>(elapsed), static_cast<float>(config::QUICKTEST_SWEEP_MS)) /
            static_cast<float>(config::QUICKTEST_SWEEP_MS);
        const float angle = phase * 2.0f * PI;
        const float panDeg = sinf(angle) * config::QUICKTEST_PAN_SWING;
        const float tiltDeg = cosf(angle) * config::QUICKTEST_TILT_SWING;
        panStepper.moveTo(lroundf(panDeg * panStepsPerDeg) * config::PAN_STEPPER_DIR_SIGN);
        tiltStepper.moveTo(lroundf(tiltDeg * tiltStepsPerDeg) * config::TILT_STEPPER_DIR_SIGN);
      }
    } else {
      headController.tick(now);
    }

    panStepper.run();
    tiltStepper.run();

#if USE_EYE_DISPLAY
    eyeLeft.update(eyeTargetX, eyeTargetY);
    eyeRight.update(eyeTargetX, eyeTargetY);
#endif
    jawController.update(now);

    vTaskDelay(pdMS_TO_TICKS(config::CONTROL_LOOP_DELAY_MS));
  }
}

void setup() {
  Serial.begin(config::HOST_SERIAL_BAUD);
  delay(200);

  g_commandQueue = xQueueCreate(config::COMMAND_QUEUE_DEPTH, sizeof(ControlMessage));
  if (!g_commandQueue) {
    Serial.println("Queue allocation failed");
    while (true) {
      delay(1000);
    }
  }

  configureSteppers();

#if USE_EYE_DISPLAY
  SPI.begin(config::EYE_SCK_PIN, config::EYE_MISO_PIN, config::EYE_MOSI_PIN, -1);
  eyeLeft.begin();
  eyeRight.begin();
#endif
  jawController.begin(config::JAW_SERVO_PIN);

  xTaskCreatePinnedToCore(serialTask, "serialTask", 4096, nullptr, 3, nullptr, 0);
  xTaskCreatePinnedToCore(controlTask, "controlTask", 6144, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(serialTestBlinkTask, "serialBlink", 2048, nullptr, 1, nullptr, 1);

  Serial.println(F("{\"status\":\"ready\"}"));
}

void loop() {
  delay(1000);
}
