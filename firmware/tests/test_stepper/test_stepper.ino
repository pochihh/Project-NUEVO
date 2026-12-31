#include "src/config.h"
#include "src/pins.h"
#include "src/modules/StepperManager.h"
#include "src/drivers/StepperMotor.h"

char commandBuffer[64];
uint8_t bufferIndex = 0;

uint32_t lastStatusTime = 0;
const uint32_t STATUS_PERIOD_MS = 2000;

ISR(TIMER3_OVF_vect) { StepperManager::timerISR(); }

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {
    ;
  }

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("  Stepper Motor Test - Phase 4"));
  Serial.println(F("========================================"));
  Serial.println();

  Serial.println(F("[Setup] Initializing stepper motors..."));
  StepperManager::init();

  for (uint8_t i = 0; i < NUM_STEPPERS; ++i) {
    StepperMotor *stepper = StepperManager::getStepper(i);
    stepper->setMaxVelocity(1000);
    stepper->setAcceleration(500);
  }

  Serial.println(F("[Setup] Initialization complete!"));
  Serial.println(F("[Setup] Timer3 running @ 10kHz for step generation"));
  Serial.println();
  Serial.println(F("Type 'help' for command list"));
  Serial.println();
}

void loop() {
  processSerialCommands();

  if (millis() - lastStatusTime >= STATUS_PERIOD_MS) {
    lastStatusTime = millis();
    printStatus();
  }
}

void processSerialCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (bufferIndex > 0) {
        commandBuffer[bufferIndex] = '\0';
        executeCommand(commandBuffer);
        bufferIndex = 0;
      }
    }

    else if (bufferIndex < sizeof(commandBuffer) - 1) {
      commandBuffer[bufferIndex++] = c;
    }

    else {
      Serial.println(F("ERROR: Command too long"));
      bufferIndex = 0;
    }
  }
}

void executeCommand(const char* cmd) {
  if (cmd[0] == '\0') return;

  if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
    printHelp();
    return;
  }

  if (strcmp(cmd, "S") == 0) {
    Serial.println(F(">>> Emergency stop ALL steppers"));
    StepperManager::emergencyStopAll();
    return;
  }

  if (strcmp(cmd, "L") == 0) {
    printLimitSwitches();
    return;
  }

  char cmdChar = cmd[0];
  uint8_t stepperId = 255;
  int32_t value1 = 0;
  int32_t value2 = 0;

  int parsed = sscanf(cmd + 1, "%hhu,%ld,%ld", &stepperId, &value1, &value2);
  if (parsed < 1) {
    parsed = sscanf(cmd + 1, "%hhu", &stepperId);
  }

  if (stepperId >= NUM_STEPPERS) {
    Serial.print(F("ERROR: Invalid stepper ID "));
    Serial.println(stepperId);
    return;
  }

  StepperMotor* stepper = StepperManager::getStepper(stepperId);
  if (!stepper) {
    Serial.println(F("ERROR: Stepper not initialized"));
    return;
  }

  switch (cmdChar) {
    case 'e':
      Serial.print(F(">>> Enable stepper "));
      Serial.println(stepperId);
      stepper->enable();
      break;

    case 'd':
      Serial.print(F(">>> Disable stepper "));
      Serial.println(stepperId);
      stepper->disable();
      break;

    case 'm':
      if (parsed >= 2) {
        Serial.print(F(">>> Move stepper "));
        Serial.print(stepperId);
        Serial.print(F(" by "));
        Serial.print(value1);
        Serial.println(F(" steps"));
        stepper->moveSteps(value1);
      } else {
        Serial.println(F("ERROR: Format: m<id>,<steps>"));
      }
      break;

    case 'p':
      if (parsed >= 2) {
        Serial.print(F(">>> Move stepper "));
        Serial.print(stepperId);
        Serial.print(F(" to position "));
        Serial.println(value1);
        stepper->moveToPosition(value1);
      } else {
        Serial.println(F("ERROR: Format: p<id>,<position>"));
      }
      break;

    case 'v':
      if (parsed >= 2 && value1 > 0) {
        Serial.print(F(">>> Set stepper "));
        Serial.print(stepperId);
        Serial.print(F(" velocity to "));
        Serial.print(value1);
        Serial.println(F(" steps/sec"));
        stepper->setMaxVelocity((uint16_t)value1);
      } else {
        Serial.println(F("ERROR: Format: v<id>,<vel> (vel > 0)"));
      }
      break;

    case 'a':
      if (parsed >= 2 && value1 > 0) {
        Serial.print(F(">>> Set stepper "));
        Serial.print(stepperId);
        Serial.print(F(" acceleration to "));
        Serial.print(value1);
        Serial.println(F(" steps/sec²"));
        stepper->setAcceleration((uint16_t)value1);
      } else {
        Serial.println(F("ERROR: Format: a<id>,<accel> (accel > 0)"));
      }
      break;

    case 'h':
      if (parsed >= 2 && (value1 == 1 || value1 == -1)) {
        Serial.print(F(">>> Homing stepper "));
        Serial.print(stepperId);
        Serial.print(F(" dir="));
        Serial.print(value1);
        Serial.print(F(" speed="));
        Serial.print(stepper->getMaxVelocity() / 4);
        Serial.println(F(" steps/sec"));
#if !defined(PIN_ST1_LIMIT) && !defined(PIN_ST2_LIMIT) && !defined(PIN_ST3_LIMIT) && !defined(PIN_ST4_LIMIT)
        Serial.println(F("WARNING: No limit pins defined — homing will not run"));
#endif
        stepper->home((int8_t)value1);
      } else {
        Serial.println(F("ERROR: Format: h<id>,<dir> (dir: 1 or -1)"));
      }
      break;

    case 's':
      Serial.print(F(">>> Emergency stop stepper "));
      Serial.println(stepperId);
      stepper->stop();
      break;

    default:
      Serial.print(F("ERROR: Unknown command '"));
      Serial.print(cmdChar);
      Serial.println(F("'"));
      break;
  }
}

void printStatus() {
  Serial.println(F("----------------------------------------"));
  Serial.println(F("Stepper Status:"));

  for (uint8_t i = 0; i < NUM_STEPPERS; i++) {
    StepperMotor* stepper = StepperManager::getStepper(i);
    if (!stepper) continue;

    Serial.print(F("  Stepper "));
    Serial.print(i);
    Serial.print(F(": "));

    if (!stepper->isEnabled()) {
      Serial.println(F("DISABLED"));
      continue;
    }

    Serial.print(F("EN "));

    StepperMotionState state = stepper->getState();
    switch (state) {
      case STEPPER_IDLE:
        Serial.print(F("[IDLE]    "));
        break;
      case STEPPER_ACCEL:
        Serial.print(F("[ACCEL]   "));
        break;
      case STEPPER_CRUISE:
        Serial.print(F("[CRUISE]  "));
        break;
      case STEPPER_DECEL:
        Serial.print(F("[DECEL]   "));
        break;
      case STEPPER_HOMING:
        Serial.print(F("[HOMING]  "));
        Serial.print(F("speed="));
        Serial.print(stepper->getMaxVelocity() / 4);
        Serial.print(F(" steps/sec  "));
        break;
      default:
        Serial.print(F("[UNKNOWN] "));
        break;
    }

    Serial.print(F("Pos: "));
    Serial.print(stepper->getPosition());

    if (stepper->isMoving()) {
      Serial.print(F(" → "));
      Serial.print(stepper->getTargetPosition());
      Serial.print(F(" ("));
      Serial.print(stepper->getStepsRemaining());
      Serial.print(F(" left)"));
    }

    Serial.print(F("  V: "));
    Serial.print(stepper->getMaxVelocity());
    Serial.print(F(" A: "));
    Serial.print(stepper->getAcceleration());

    Serial.println();
  }
  Serial.println(F("----------------------------------------"));
}

void printLimitSwitches() {
  uint8_t activeState = LIMIT_ACTIVE_LOW ? LOW : HIGH;
  Serial.println(F("Limit switch states:"));
#if defined(PIN_ST1_LIMIT)
  Serial.print(F("  ST1 (pin "));
  Serial.print(PIN_ST1_LIMIT);
  Serial.print(F("): "));
  Serial.println(digitalRead(PIN_ST1_LIMIT) == activeState ? F("TRIGGERED") : F("open"));
#else
  Serial.println(F("  ST1: not configured"));
#endif
#if defined(PIN_ST2_LIMIT)
  Serial.print(F("  ST2 (pin "));
  Serial.print(PIN_ST2_LIMIT);
  Serial.print(F("): "));
  Serial.println(digitalRead(PIN_ST2_LIMIT) == activeState ? F("TRIGGERED") : F("open"));
#else
  Serial.println(F("  ST2: not configured"));
#endif
#if defined(PIN_ST3_LIMIT)
  Serial.print(F("  ST3 (pin "));
  Serial.print(PIN_ST3_LIMIT);
  Serial.print(F("): "));
  Serial.println(digitalRead(PIN_ST3_LIMIT) == activeState ? F("TRIGGERED") : F("open"));
#else
  Serial.println(F("  ST3: not configured"));
#endif
#if defined(PIN_ST4_LIMIT)
  Serial.print(F("  ST4 (pin "));
  Serial.print(PIN_ST4_LIMIT);
  Serial.print(F("): "));
  Serial.println(digitalRead(PIN_ST4_LIMIT) == activeState ? F("TRIGGERED") : F("open"));
#else
  Serial.println(F("  ST4: not configured"));
#endif
}

void printHelp() {
  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("  Stepper Motor Test Commands"));
  Serial.println(F("========================================"));
  Serial.println(F("Control:"));
  Serial.println(F("  e<id>          - Enable stepper (id: 0-3)"));
  Serial.println(F("  d<id>          - Disable stepper"));
  Serial.println(F("  m<id>,<steps>  - Move relative steps"));
  Serial.println(F("  p<id>,<pos>    - Move to absolute position"));
  Serial.println(F("  v<id>,<vel>    - Set max velocity (steps/sec)"));
  Serial.println(F("  a<id>,<accel>  - Set acceleration (steps/sec²)"));
  Serial.println(F("  h<id>,<dir>    - Home stepper (dir: 1 or -1)"));
  Serial.println(F("  s<id>          - Emergency stop stepper"));
  Serial.println(F("  S              - Stop all steppers"));
  Serial.println();
  Serial.println(F("Info:"));
  Serial.println(F("  ?              - Print status (auto every 2s)"));
  Serial.println(F("  L              - Read all limit switch states"));
  Serial.println(F("  help           - Show this help"));
  Serial.println();
  Serial.println(F("Examples:"));
  Serial.println(F("  e0             - Enable stepper 0"));
  Serial.println(F("  v0,500         - Set stepper 0 to 500 steps/sec"));
  Serial.println(F("  a0,300         - Set stepper 0 to 300 steps/sec^2"));
  Serial.println(F("  m0,200         - Move stepper 0 forward 200 steps"));
  Serial.println(F("  m0,-200        - Move stepper 0 backward 200 steps"));
  Serial.println(F("  p0,0           - Return stepper 0 to position 0"));
  Serial.println(F("  h0,-1          - Home stepper 0 (negative dir, toward limit)"));
  Serial.println();
  Serial.println(F("Homing test sequence:"));
  Serial.println(F("  1. L           - Verify limit switch reads 'open'"));
  Serial.println(F("  2. e0          - Enable stepper 0"));
  Serial.println(F("  3. v0,400      - Set velocity (homing runs at v/4 = 100 steps/sec)"));
  Serial.println(F("  4. h0,-1       - Start homing toward limit switch"));
  Serial.println(F("  5. L           - While running: manually trigger switch to confirm"));
  Serial.println(F("  6. ?           - Confirm state=IDLE and position=0 after homing"));
  Serial.println(F("  7. m0,200      - Move away from home to verify position tracking"));
  Serial.println(F("========================================"));
  Serial.println();
}
