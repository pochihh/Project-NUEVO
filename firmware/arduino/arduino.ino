#include "src/config.h"
#include "src/pins.h"
#include "src/Scheduler.h"
#include "src/ISRScheduler.h"
#include "src/SystemManager.h"
#include "src/utility.h"

#include "src/modules/MessageCenter.h"
#include "src/modules/DebugLog.h"
#include "src/modules/DCMotorBringup.h"
#include "src/modules/LoopMonitor.h"
#include "src/modules/MotorControlCoordinator.h"
#include "src/modules/PersistentStorage.h"
#include "src/modules/SafetyManager.h"
#include "src/modules/StatusReporter.h"

#include "src/modules/EncoderCounter.h"
#include "src/drivers/DCMotor.h"

#include "src/modules/StepperManager.h"
#include "src/drivers/ServoController.h"

#include "src/modules/RobotKinematics.h"
#include "src/modules/SensorManager.h"
#include "src/modules/UserIO.h"

#if ENCODER_1_MODE == ENCODER_2X
EncoderCounter2x encoder1;
#else
EncoderCounter4x encoder1;
#endif

#if ENCODER_2_MODE == ENCODER_2X
EncoderCounter2x encoder2;
#else
EncoderCounter4x encoder2;
#endif

#if ENCODER_3_MODE == ENCODER_2X
EncoderCounter2x encoder3;
#else
EncoderCounter4x encoder3;
#endif

#if ENCODER_4_MODE == ENCODER_2X
EncoderCounter2x encoder4;
#else
EncoderCounter4x encoder4;
#endif

DCMotor dcMotors[NUM_DC_MOTORS];

static bool hasActiveDcControl() {
  if (SystemManager::getState() != SYS_STATE_RUNNING) {
    return false;
  }

  for (uint8_t i = 0; i < NUM_DC_MOTORS; i++) {
    if (dcMotors[i].isEnabled()) {
      return true;
    }
  }

  return false;
}

ISR(TIMER1_OVF_vect) {
  uint16_t t0 = Utility::readTimer1CounterTicks();
  bool running = hasActiveDcControl();
  uint16_t pidRoundSpanUs =
      MotorControlCoordinator::servicePidIsrSlice(dcMotors, NUM_DC_MOTORS, running);

  if (pidRoundSpanUs) LoopMonitor::record(SLOT_PID_ROUND, pidRoundSpanUs);

  LoopMonitor::record(SLOT_PID_ISR,
                      Utility::timerTicksToUs(
                          (uint16_t)(Utility::readTimer1CounterTicks() - t0)));
}

ISR(TIMER3_OVF_vect) {
  uint16_t t0 = Utility::readTimer3CounterTicks();
  StepperManager::timerISR();
  LoopMonitor::record(SLOT_STEPPER_ISR,
                      Utility::timerTicksToUs(
                          (uint16_t)(Utility::readTimer3CounterTicks() - t0)));
}

void taskUART() {
#if DEBUG_PINS_ENABLED
  digitalWrite(DEBUG_PIN_UART_TASK, HIGH);
#endif

  uint32_t taskStartUs = micros();

  MessageCenter::checkHeartbeatTimeout();
#if DEBUG_PINS_ENABLED
  digitalWrite(DEBUG_PIN_UART_TX, HIGH);
#endif
  MessageCenter::processDeferred();
  MessageCenter::sendTelemetry();
#if DEBUG_PINS_ENABLED
  digitalWrite(DEBUG_PIN_UART_TX, LOW);
#endif

  uint16_t elapsed = Utility::clampElapsedUs(micros() - taskStartUs);
  MessageCenter::recordLoopTime(elapsed);
  LoopMonitor::record(SLOT_UART_TASK, elapsed);

#if DEBUG_PINS_ENABLED
  if (elapsed > UART_TASK_BUDGET_US) {
    digitalWrite(DEBUG_PIN_UART_LATE, HIGH);
    digitalWrite(DEBUG_PIN_UART_LATE, LOW);
  }
  digitalWrite(DEBUG_PIN_UART_TASK, LOW);
#endif
}

void taskMotors() {
  if (!hasActiveDcControl()) {
    MotorControlCoordinator::resetForNonRunningTask();
    return;
  }

  uint32_t requestedRound = 0;
  uint8_t slotSnapshot = 0;
  if (!MotorControlCoordinator::beginCompute(requestedRound, slotSnapshot)) {
    return;
  }

  uint32_t taskStartUs = micros();
  do {
    dcMotors[slotSnapshot].service();
    MotorControlCoordinator::finishCompute(requestedRound);

    if (!MotorControlCoordinator::hasPendingRound()) {
      break;
    }

    if (Utility::clampElapsedUs(micros() - taskStartUs) >= MOTOR_TASK_CATCHUP_BUDGET_US) {
      break;
    }
  } while (MotorControlCoordinator::beginCompute(requestedRound, slotSnapshot));

  LoopMonitor::record(SLOT_MOTOR_TASK, Utility::clampElapsedUs(micros() - taskStartUs));
}

void taskMotorFeedback() {
  bool odomNeedsReseed = false;
  const uint8_t leftMotorId = RobotKinematics::getLeftMotorId();
  const uint8_t rightMotorId = RobotKinematics::getRightMotorId();
  for (uint8_t i = 0; i < NUM_DC_MOTORS; i++) {
    dcMotors[i].refreshFeedback();
    if ((i == leftMotorId || i == rightMotorId) &&
        dcMotors[i].consumeEncoderResetEvent()) {
      odomNeedsReseed = true;
    }
  }

  const int32_t leftTicks = dcMotors[leftMotorId].getPosition();
  const int32_t rightTicks = dcMotors[rightMotorId].getPosition();
  if (odomNeedsReseed) {
    RobotKinematics::reseed(leftTicks, rightTicks);
  }
}

void taskSensors() {
  uint32_t t0 = micros();
  SensorManager::tick();

  const uint8_t leftMotorId = RobotKinematics::getLeftMotorId();
  const uint8_t rightMotorId = RobotKinematics::getRightMotorId();
  RobotKinematics::update(
    dcMotors[leftMotorId].getPosition(),
    dcMotors[rightMotorId].getPosition(),
    dcMotors[leftMotorId].getVelocity(),
    dcMotors[rightMotorId].getVelocity());

  UserIO::sampleInputs();
  LoopMonitor::record(SLOT_SENSOR_TASK, Utility::clampElapsedUs(micros() - t0));
}

void taskUserIO() {
  uint32_t t0 = micros();
  UserIO::serviceTask();
  LoopMonitor::record(SLOT_USERIO, Utility::clampElapsedUs(micros() - t0));
}

#if SERVO_CONTROLLER_ENABLED
void taskI2CRetry() {
  if (!ServoController::isInitialized()) {
    ServoController::init();
    if (ServoController::isInitialized()) {
      if (MessageCenter::getServoEnabledMask()) ServoController::enable();
#ifdef DEBUG_SERVO
      DEBUG_SERIAL.println(F("[I2C Retry] PCA9685 servo driver initialized"));
#endif
    }
  }
}
#endif

void encoderISR_M1_A() {
#if DEBUG_PINS_ENABLED
  digitalWrite(DEBUG_PIN_ENCODER_ISR, HIGH);
#endif
  encoder1.onInterruptA();
#if DEBUG_PINS_ENABLED
  digitalWrite(DEBUG_PIN_ENCODER_ISR, LOW);
#endif
}

void encoderISR_M1_B() {
  encoder1.onInterruptB();
}

void encoderISR_M2_A() {
  encoder2.onInterruptA();
}

void encoderISR_M2_B() {
  encoder2.onInterruptB();
}

ISR(PCINT2_vect) { encoder3.onInterruptA(); }
ISR(PCINT0_vect) { encoder4.onInterruptA(); }

void setup() {
  SystemManager::init();

  DEBUG_SERIAL_PORT.begin(DEBUG_BAUD_RATE);
  DebugLog::init();
  DebugLog::setPassthrough(true);
  MotorControlCoordinator::init();
  PersistentStorage::init();
  Utility::printStartupBanner();

  DEBUG_SERIAL.println(F("[Setup] Initializing soft scheduler..."));
  Scheduler::init();
  Utility::initDebugPins();

  DEBUG_SERIAL.println(F("[Setup] Initializing sensors..."));
  SensorManager::init();

  DEBUG_SERIAL.println(F("[Setup] Initializing user I/O..."));
  UserIO::init();

#if SERVO_CONTROLLER_ENABLED
  DEBUG_SERIAL.println(F("[Setup] Initializing servo controller..."));
  ServoController::init();
  if (ServoController::isInitialized()) {
    DEBUG_SERIAL.println(F("  - PCA9685 initialized (50Hz PWM)"));
  } else {
    DEBUG_SERIAL.println(F("  - PCA9685 not detected"));
  }
#endif

  DEBUG_SERIAL.println(F("[Setup] Initializing stepper motors..."));
  StepperManager::init();

  DEBUG_SERIAL.println(F("[Setup] Initializing DC motors and encoders..."));
  DEBUG_SERIAL.print(F("  - Encoder resolution: "));
  DEBUG_SERIAL.print(DCMotorBringup::countsPerRev());
  DEBUG_SERIAL.println(F(" counts/rev"));
  DCMotorBringup::initAll(dcMotors,
                          encoder1,
                          encoder2,
                          encoder3,
                          encoder4);
  DEBUG_SERIAL.println(F("  - 4 DC motors initialized"));

  DEBUG_SERIAL.println(F("[Setup] Attaching encoder interrupts..."));
  ISRScheduler::attachDcEncoderInterrupts(encoderISR_M1_A,
                                          encoderISR_M1_B,
                                          encoderISR_M2_A,
                                          encoderISR_M2_B);
  DEBUG_SERIAL.println(F("  - Motor 1/2 encoder ISRs attached (hardware INT)"));
  ISRScheduler::attachDcEncoderPcints();
  DEBUG_SERIAL.println(F("  - Motor 3/4 encoder ISRs attached (PCINT)"));

  Scheduler::registerTask(taskUART, 1000 / UART_COMMS_FREQ_HZ, 0);
  Scheduler::registerTask(SafetyManager::check, 1000 / SENSOR_UPDATE_FREQ_HZ, 1);
  Scheduler::registerTask(taskMotorFeedback, 1000 / MOTOR_UPDATE_FREQ_HZ, 2);
  Scheduler::registerTask(taskSensors, 1000 / SENSOR_UPDATE_FREQ_HZ, 3);
  Scheduler::registerTask(taskUserIO, 1000 / USER_IO_FREQ_HZ, 4);
#if DEBUG_REPORT_VERBOSE
  Scheduler::registerTask(StatusReporter::task, 1000 / STATUS_REPORT_HZ, 5);
#endif
  Scheduler::registerTask(StatusReporter::reportFaults, FAULT_EVENT_MIN_INTERVAL_MS, 6);
#if SERVO_CONTROLLER_ENABLED
  Scheduler::registerTask(taskI2CRetry, 1000, 7);
#endif

  if (SystemManager::triggerBootCompleted()) {
    DEBUG_SERIAL.println(F("[Setup] System state -> IDLE"));
  } else {
    DEBUG_SERIAL.println(F("[Setup] System state transition to IDLE rejected"));
  }

  DEBUG_SERIAL.println(F("[Setup] Starting hard real-time ISRs (Timer1 + Timer3; Timer2/Timer4 PWM)..."));
  ISRScheduler::init();
  UserIO::syncOutputs();
  Utility::printStartupSummary();
  DebugLog::setPassthrough(false);
  MessageCenter::init();
}

static void serviceControlAndRx() {
  if (MotorControlCoordinator::hasPendingRound()) taskMotors();
#if DEBUG_PINS_ENABLED
  digitalWrite(DEBUG_PIN_UART_RX, HIGH);
#endif
  MessageCenter::drainUart();
#if DEBUG_PINS_ENABLED
  digitalWrite(DEBUG_PIN_UART_RX, LOW);
#endif
}

void loop() {
#if DEBUG_REPORT_VERBOSE
  StatusReporter::recordLoopGap();
  StatusReporter::updateWindowPeaks();
#endif
  serviceControlAndRx();
  for (uint8_t i = 0; i < 4 && Scheduler::tick(); ++i) {
    if (MotorControlCoordinator::hasPendingRound()) taskMotors();
  }
  serviceControlAndRx();
  if (MotorControlCoordinator::hasPendingRound()) return;
#if DEBUG_REPORT_VERBOSE
  StatusReporter::emitChunk();
  const uint32_t start = micros();
#endif
  DebugLog::flush();
#if DEBUG_REPORT_VERBOSE
  StatusReporter::recordFlushTimingUs(Utility::clampElapsedUs(micros() - start));
#endif
}
