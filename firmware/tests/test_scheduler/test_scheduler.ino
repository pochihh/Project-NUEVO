#include "src/config.h"
#include "src/pins.h"
#include "src/Scheduler.h"

#define TASK_LED_GREEN_PERIOD   500
#define TASK_LED_BLUE_PERIOD    1000
#define TASK_LED_ORANGE_PERIOD  2000
#define TASK_LED_RED_PERIOD     5000

#define HEARTBEAT_PULSE_MS      100

bool ledGreenState = false;
bool ledBlueState = false;
bool ledOrangeState = false;
uint32_t heartbeatStartTime = 0;

uint32_t taskGreenCount = 0;
uint32_t taskBlueCount = 0;
uint32_t taskOrangeCount = 0;
uint32_t taskRedCount = 0;

void taskToggleLEDGreen() {
  ledGreenState = !ledGreenState;
  digitalWrite(PIN_LED_GREEN, ledGreenState ? HIGH : LOW);
  taskGreenCount++;

#ifdef DEBUG_SCHEDULER
  Serial.print(F("[Task] LED_GREEN toggled: "));
  Serial.print(ledGreenState ? F("ON") : F("OFF"));
  Serial.print(F(" (count: "));
  Serial.print(taskGreenCount);
  Serial.println(F(")"));
#endif
}

void taskToggleLEDBlue() {
  ledBlueState = !ledBlueState;
  digitalWrite(PIN_LED_BLUE, ledBlueState ? HIGH : LOW);
  taskBlueCount++;

#ifdef DEBUG_SCHEDULER
  Serial.print(F("[Task] LED_BLUE toggled: "));
  Serial.print(ledBlueState ? F("ON") : F("OFF"));
  Serial.print(F(" (count: "));
  Serial.print(taskBlueCount);
  Serial.println(F(")"));
#endif
}

void taskToggleLEDOrange() {
  ledOrangeState = !ledOrangeState;
  digitalWrite(PIN_LED_ORANGE, ledOrangeState ? HIGH : LOW);
  taskOrangeCount++;

#ifdef DEBUG_SCHEDULER
  Serial.print(F("[Task] LED_ORANGE toggled: "));
  Serial.print(ledOrangeState ? F("ON") : F("OFF"));
  Serial.print(F(" (count: "));
  Serial.print(taskOrangeCount);
  Serial.println(F(")"));
#endif
}

void taskHeartbeat() {
  digitalWrite(PIN_LED_RED, HIGH);
  heartbeatStartTime = millis();
  taskRedCount++;

#ifdef DEBUG_SCHEDULER
  Serial.print(F("[Task] Heartbeat pulse #"));
  Serial.println(taskRedCount);
#endif
}

void setup() {
  Serial.begin(DEBUG_BAUD_RATE);
  while (!Serial && millis() < 2000) {
    ;
  }

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("  Scheduler Test - Phase 1"));
  Serial.println(F("  Multi-LED Blink Pattern"));
  Serial.println(F("========================================"));
  Serial.println();

  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_BLUE, OUTPUT);
  pinMode(PIN_LED_ORANGE, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);

  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_BLUE, LOW);
  digitalWrite(PIN_LED_ORANGE, LOW);
  digitalWrite(PIN_LED_RED, LOW);

  Serial.println(F("[Setup] LED pins configured"));

  Serial.println(F("[Setup] Initializing scheduler..."));
  Scheduler::init();

  Serial.println(F("[Setup] Registering tasks..."));

  int8_t taskId;

  taskId = Scheduler::registerTask(taskToggleLEDGreen, TASK_LED_GREEN_PERIOD, 0);
  if (taskId >= 0) {
    Serial.print(F("  - LED_GREEN: Task #"));
    Serial.print(taskId);
    Serial.print(F(" @ "));
    Serial.print(TASK_LED_GREEN_PERIOD);
    Serial.println(F("ms (Priority 0)"));
  }

  taskId = Scheduler::registerTask(taskToggleLEDBlue, TASK_LED_BLUE_PERIOD, 1);
  if (taskId >= 0) {
    Serial.print(F("  - LED_BLUE: Task #"));
    Serial.print(taskId);
    Serial.print(F(" @ "));
    Serial.print(TASK_LED_BLUE_PERIOD);
    Serial.println(F("ms (Priority 1)"));
  }

  taskId = Scheduler::registerTask(taskToggleLEDOrange, TASK_LED_ORANGE_PERIOD, 2);
  if (taskId >= 0) {
    Serial.print(F("  - LED_ORANGE: Task #"));
    Serial.print(taskId);
    Serial.print(F(" @ "));
    Serial.print(TASK_LED_ORANGE_PERIOD);
    Serial.println(F("ms (Priority 2)"));
  }

  taskId = Scheduler::registerTask(taskHeartbeat, TASK_LED_RED_PERIOD, 3);
  if (taskId >= 0) {
    Serial.print(F("  - Heartbeat: Task #"));
    Serial.print(taskId);
    Serial.print(F(" @ "));
    Serial.print(TASK_LED_RED_PERIOD);
    Serial.println(F("ms (Priority 3)"));
  }

  Serial.println();
  Serial.println(F("[Setup] Expected Behavior:"));
  Serial.println(F("  - LED_GREEN: Blinks at 2 Hz (500ms period)"));
  Serial.println(F("  - LED_BLUE: Blinks at 1 Hz (1000ms period)"));
  Serial.println(F("  - LED_ORANGE: Blinks at 0.5 Hz (2000ms period)"));
  Serial.println(F("  - LED_RED: Heartbeat pulse every 5 seconds"));
  Serial.println();

  Serial.println(F("[Setup] Test started. Observe LED patterns."));
  Serial.println(F("[Setup] Press Ctrl+C to stop."));
  Serial.println();
}

void loop() {
  Scheduler::tick();

  if (heartbeatStartTime > 0 && (millis() - heartbeatStartTime) >= HEARTBEAT_PULSE_MS) {
    digitalWrite(PIN_LED_RED, LOW);
    heartbeatStartTime = 0;
  }

  static uint32_t lastStatusTime = 0;
  if (millis() - lastStatusTime >= 10000) {
    lastStatusTime = millis();

    Serial.println();
    Serial.println(F("========== Status Report =========="));
    Serial.print(F("Uptime: "));
    Serial.print(millis() / 1000);
    Serial.println(F(" seconds"));
    Serial.print(F("LED_GREEN executions: "));
    Serial.println(taskGreenCount);
    Serial.print(F("LED_BLUE executions: "));
    Serial.println(taskBlueCount);
    Serial.print(F("LED_ORANGE executions: "));
    Serial.println(taskOrangeCount);
    Serial.print(F("Heartbeat pulses: "));
    Serial.println(taskRedCount);
    Serial.println(F("==================================="));
    Serial.println();
  }
}
