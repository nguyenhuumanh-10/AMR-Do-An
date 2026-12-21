#include <Arduino.h>
#include <ctype.h>
#include <string.h>

// Same ESP32 wiring as esp-nav2-final. NC limits close to GND.
constexpr uint8_t LIFT_RPWM = 18;  // UP
constexpr uint8_t LIFT_LPWM = 19;  // DOWN
constexpr uint8_t LIFT_EN = 21;
constexpr uint8_t MAX_PIN = 22;
constexpr uint8_t MIN_PIN = 4;
constexpr uint8_t WHEEL_OUTPUTS[] = {27, 23, 25, 26, 13, 14};

constexpr uint32_t PWM_HZ = 1000;
constexpr uint8_t PWM_BITS = 12;
constexpr uint32_t FULL_DUTY = (1UL << PWM_BITS) - 1;
constexpr uint32_t STROKE_TIMEOUT_MS = 8000;
constexpr uint32_t BETWEEN_STROKES_MS = 1200;
// Bench-only comparison for a cylinder with an independent internal cutoff.
constexpr uint32_t EXTRA_DOWN_MS = 50;
constexpr uint32_t MIN_CHECK_MS = 30;
constexpr size_t COMMAND_SIZE = 24;

enum class Direction { Off, Up, Down };

struct Limits {
  bool minOpen;
  bool maxOpen;
};

Direction direction = Direction::Off;
bool pwmReady = false;
bool faultLatched = false;
bool extraDown = false;
bool sawMin = false;
uint32_t firstMinAt = 0;
bool checkingMin = false;
bool minHeld = false;
uint32_t startedAt = 0;
uint32_t stoppedAt = 0;
Limits lastReported = {};
char command[COMMAND_SIZE] = {};
size_t commandLength = 0;
bool discardCommand = false;

Limits readLimits() {
  return {digitalRead(MIN_PIN) == HIGH, digitalRead(MAX_PIN) == HIGH};
}

const char *directionName() {
  if (direction == Direction::Up) return "UP";
  if (direction == Direction::Down) return "DOWN";
  return "OFF";
}

void motorOff() {
  digitalWrite(LIFT_EN, LOW);
  ledcWrite(LIFT_RPWM, 0);
  ledcWrite(LIFT_LPWM, 0);
}

void printStatus(const char *event, Limits limits) {
  if (Serial.availableForWrite() < 100) return;
  lastReported = limits;
  Serial.printf("%lu %s dir=%s MIN=%d MAX=%d fault=%d\n",
                (unsigned long)millis(), event, directionName(),
                (int)limits.minOpen, (int)limits.maxOpen, (int)faultLatched);
}

void stopStroke(const char *reason, Limits limits, bool latchFault) {
  motorOff();
  stoppedAt = millis();
  const uint32_t elapsed = direction == Direction::Off ? 0 : stoppedAt - startedAt;
  direction = Direction::Off;
  faultLatched = faultLatched || latchFault;
  checkingMin = false;
  if (Serial.availableForWrite() >= 128) {
    Serial.printf("Motor OFF after %lu ms\n", (unsigned long)elapsed);
  }
  printStatus(reason, limits);
}

void startStroke(Direction requested, bool allowExtraDown) {
  const Limits limits = readLimits();
  if (limits.minOpen && limits.maxOpen) {
    stopStroke("ERR_BOTH_LIMITS_OPEN", limits, true);
    return;
  }
  if (!pwmReady || faultLatched) {
    printStatus("ERR_FAULT_LATCHED", limits);
    return;
  }
  if (direction != Direction::Off) {
    printStatus("ERR_STROKE_ACTIVE", limits);
    return;
  }
  if (requested == Direction::Up ? limits.maxOpen : limits.minOpen) {
    printStatus(requested == Direction::Up ? "MAX_ALREADY_OPEN" : "MIN_ALREADY_OPEN", limits);
    return;
  }
  if (millis() - stoppedAt < BETWEEN_STROKES_MS) {
    printStatus("ERR_WAIT_BETWEEN_STROKES", limits);
    return;
  }

  motorOff();
  const uint8_t drivePin = requested == Direction::Up ? LIFT_RPWM : LIFT_LPWM;
  if (!ledcWrite(drivePin, FULL_DUTY)) {
    stopStroke("ERR_PWM_WRITE", limits, true);
    return;
  }

  // Read again with EN still off, just before granting motor power.
  const Limits beforeEnable = readLimits();
  if (beforeEnable.minOpen && beforeEnable.maxOpen) {
    stopStroke("ERR_BOTH_LIMITS_OPEN", beforeEnable, true);
    return;
  }
  if (requested == Direction::Up ? beforeEnable.maxOpen : beforeEnable.minOpen) {
    stopStroke("TARGET_INPUT_ALREADY_OPEN", beforeEnable, false);
    return;
  }
  extraDown = allowExtraDown;
  sawMin = false;
  startedAt = millis();
  direction = requested;
  digitalWrite(LIFT_EN, HIGH);
  printStatus("STROKE_STARTED", beforeEnable);
}

void watchLimits() {
  const Limits limits = readLimits();
  if (limits.minOpen && limits.maxOpen && !faultLatched) {
    stopStroke("ERR_BOTH_LIMITS_OPEN", limits, true);
    return;
  }
  if ((direction == Direction::Up && limits.maxOpen) ||
      (direction == Direction::Down && limits.minOpen && !extraDown)) {
    stopStroke(direction == Direction::Up ? "MAX_INPUT_OPEN" : "MIN_INPUT_OPEN", limits, false);
    return;
  }

  const uint32_t now = millis();
  if (direction != Direction::Off && now - startedAt >= STROKE_TIMEOUT_MS) {
    stopStroke("ERR_LIMIT_TIMEOUT_NO_SWITCH", limits, true);
    return;
  }
  if (direction == Direction::Down && extraDown) {
    // The first MIN edge starts the timer. Bounce cannot extend it.
    if (!sawMin && limits.minOpen) {
      sawMin = true;
      firstMinAt = now;
      printStatus("MIN_FIRST_OPEN", limits);
    }
    if (sawMin && now - firstMinAt >= EXTRA_DOWN_MS) {
      stopStroke("DOWN_EXTRA_OFF", limits, false);
      const Limits afterStop = readLimits();
      checkingMin = true;
      minHeld = afterStop.minOpen && !afterStop.maxOpen;
      return;
    }
  }
  if (checkingMin) {
    minHeld = minHeld && limits.minOpen && !limits.maxOpen;
    if (now - stoppedAt >= MIN_CHECK_MS) {
      checkingMin = false;
      printStatus(minHeld ? "MIN_HELD_AFTER_STOP" : "MIN_RELEASED_AFTER_STOP", limits);
    }
  }
  if (limits.minOpen != lastReported.minOpen || limits.maxOpen != lastReported.maxOpen) {
    printStatus("LIMIT_CHANGED", limits);
  }
}

void handleCommand() {
  if (strcmp(command, "UP MAX") == 0) {
    startStroke(Direction::Up, false);
  } else if (strcmp(command, "DOWN MAX") == 0) {
    startStroke(Direction::Down, false);
  } else if (strcmp(command, "DOWN EXTRA") == 0) {
    startStroke(Direction::Down, true);
  } else if (strcmp(command, "STOP") == 0) {
    stopStroke("OPERATOR_STOP", readLimits(), false);
  } else if (strcmp(command, "STATUS") == 0) {
    printStatus("STATUS", readLimits());
  }
}

void readSerialByte() {
  if (!Serial.available()) return;
  const char value = (char)Serial.read();
  if (value == '\r' || value == '\n') {
    if (!discardCommand && commandLength > 0) {
      command[commandLength] = '\0';
      handleCommand();
    }
    commandLength = 0;
    discardCommand = false;
  } else if (commandLength + 1 < sizeof(command) && !discardCommand) {
    command[commandLength++] = (char)toupper((unsigned char)value);
  } else {
    discardCommand = true;
  }
}

void setup() {
  pinMode(LIFT_EN, OUTPUT);
  digitalWrite(LIFT_EN, LOW);
  for (const uint8_t pin : WHEEL_OUTPUTS) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  pinMode(MIN_PIN, INPUT_PULLUP);
  pinMode(MAX_PIN, INPUT_PULLUP);

  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  const bool rightAttached = ledcAttach(LIFT_RPWM, PWM_HZ, PWM_BITS);
  const bool leftAttached = ledcAttach(LIFT_LPWM, PWM_HZ, PWM_BITS);
  pwmReady = rightAttached && leftAttached;
  motorOff();
  if (!pwmReady) faultLatched = true;

  Serial.println("TEST NANG HA | UP MAX | DOWN MAX | DOWN EXTRA | STOP | STATUS");
  Serial.println("NC inputs: 0=closed, 1=open (limit or open circuit)");
  printStatus(pwmReady ? "READY" : "ERR_PWM_SETUP", readLimits());
}

void loop() {
  watchLimits();
  readSerialByte();
}
