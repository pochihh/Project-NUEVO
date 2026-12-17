#ifndef CONFIG_H
#define CONFIG_H

#define FIRMWARE_VERSION        0x00090900
#define TLV_PROTOCOL_VERSION_MAJOR 4
#define TLV_PROTOCOL_VERSION_MINOR 0
#define BOARD_REVISION          0

#define RPI_BAUD_RATE           200000
#define RPI_UART_RX_BUFFER_SIZE 512
#define HEARTBEAT_TIMEOUT_MS    500

#define I2C_INIT_CLOCK_HZ       100000
#define I2C_BUS_CLOCK_HZ        400000
#define SERVO_I2C_CLOCK_HZ      100000
#define I2C_WIRE_TIMEOUT_US     5000

#define UART_COMMS_FREQ_HZ      100
#define MOTOR_UPDATE_FREQ_HZ    200
#define SENSOR_UPDATE_FREQ_HZ   100
#define IMU_UPDATE_FREQ_HZ      25
#define USER_IO_FREQ_HZ         20

#define DEBUG_REPORT_VERBOSE    0
#define STATUS_REPORT_HZ        1
#define FAULT_EVENT_MIN_INTERVAL_MS 100

#define DEBUG_BAUD_RATE         115200
#define DEBUG_LOG_BUFFER_SIZE   384
#define DEBUG_PRINTF_BUFFER_SIZE 192
#define DEBUG_FLUSH_MAX_BYTES_PER_PASS 16

#define NUM_DC_MOTORS           4

#define DC_MOTOR_1_DIR_INVERTED 1
#define DC_MOTOR_2_DIR_INVERTED 1
#define DC_MOTOR_3_DIR_INVERTED 1
#define DC_MOTOR_4_DIR_INVERTED 1

#define NUM_STEPPERS            4
#define NUM_SERVO_CHANNELS      16
#define SERVO_CONTROLLER_ENABLED 1

#define ENCODER_PPR             1440

#define ENCODER_2X              2
#define ENCODER_4X              4

#define ENCODER_1_MODE          ENCODER_4X
#define ENCODER_2_MODE          ENCODER_4X
#define ENCODER_3_MODE          ENCODER_4X
#define ENCODER_4_MODE          ENCODER_4X

#define ENCODER_1_DIR_INVERTED  0
#define ENCODER_2_DIR_INVERTED  0
#define ENCODER_3_DIR_INVERTED  0
#define ENCODER_4_DIR_INVERTED  0

#define WHEEL_DIAMETER_MM   74.0f
#define WHEEL_BASE_MM       333.0f
#define INITIAL_THETA       90.0f

#define ODOM_LEFT_MOTOR     0
#define ODOM_LEFT_MOTOR_DIR_INVERTED 0
#define ODOM_RIGHT_MOTOR    1
#define ODOM_RIGHT_MOTOR_DIR_INVERTED 1

#define DC_PID_FREQ_HZ          (MOTOR_UPDATE_FREQ_HZ * NUM_DC_MOTORS)

#define STEPPER_TIMER_FREQ_HZ   10000
#define STEPPER_MAX_RATE_SPS    5000

#define ENCODER_STALL_DETECTION     0
#define ENCODER_FAIL_PWM_THRESHOLD  51
#define ENCODER_FAIL_TIMEOUT_MS     500
#define DC_CURRENT_SENSE_ENABLED    0
#define MOTOR_TASK_CATCHUP_BUDGET_US 1000
#define UART_TASK_BUDGET_US      10000

#define PID_ISR_UART_BUDGET_US      80
#define STEPPER_ISR_UART_BUDGET_US  60

#define PID_ROUND_BUDGET_US    (1000000UL / MOTOR_UPDATE_FREQ_HZ)

class HardwareSerial;
class Print;
extern HardwareSerial &DEBUG_SERIAL_PORT;
extern Print &DEBUG_SERIAL;

#define DEVICE_ID               0x01
#define ENABLE_CRC_CHECK        1

#define VELOCITY_LOWPASS_CONST  0.50f
#define VELOCITY_ZERO_TIMEOUT   50

#define DEFAULT_POS_KP          5.0f
#define DEFAULT_POS_KI          0.0f
#define DEFAULT_POS_KD          0.5f

#define DEFAULT_VEL_KP          0.2f
#define DEFAULT_VEL_KI          4.0f
#define DEFAULT_VEL_KD          0.0f

#define PID_OUTPUT_MAX          255

#define IMU_ENABLED             0
#define IMU_AD0_VAL             1
#define IMU_ACCEL_RANGE_G       2
#define IMU_GYRO_RANGE_DPS      250

#define FUSION_GAIN             0.2f
#define FUSION_GYRO_RECOVERY_DPS 0.0f
#define FUSION_ACCEL_REJECTION  10.0f
#define FUSION_MAG_REJECTION    20.0f
#define FUSION_RECOVERY_PERIOD  5
#define MAG_CAL_MIN_SAMPLES     50

#define VBAT_ENABLED            1
#define V5_ENABLED              1
#define VSERVO_ENABLED          1

#define BATTERY_NIMH_8CELL    1
#define BATTERY_NIMH_10CELL   2
#define BATTERY_LIPO_2S       3
#define BATTERY_LIPO_3S       4
#define BATTERY_LIPO_4S       5
#define BATTERY_LIPO_5S       6
#define BATTERY_LIPO_6S       7
#define BATTERY_CUSTOM        99

#define BATTERY_TYPE    BATTERY_NIMH_10CELL

#if   BATTERY_TYPE == BATTERY_NIMH_8CELL
  #define VBAT_WARN_V           8.4f
  #define VBAT_CUTOFF_V         8.0f
  #define VBAT_OVERVOLTAGE_V   12.5f
#elif BATTERY_TYPE == BATTERY_NIMH_10CELL
  #define VBAT_WARN_V          10.5f
  #define VBAT_CUTOFF_V        10.0f
  #define VBAT_OVERVOLTAGE_V   15.5f
#elif BATTERY_TYPE == BATTERY_LIPO_2S
  #define VBAT_WARN_V           7.0f
  #define VBAT_CUTOFF_V         6.6f
  #define VBAT_OVERVOLTAGE_V    8.6f
#elif BATTERY_TYPE == BATTERY_LIPO_3S
  #define VBAT_WARN_V          10.5f
  #define VBAT_CUTOFF_V         9.9f
  #define VBAT_OVERVOLTAGE_V   12.9f
#elif BATTERY_TYPE == BATTERY_LIPO_4S
  #define VBAT_WARN_V          14.0f
  #define VBAT_CUTOFF_V        13.2f
  #define VBAT_OVERVOLTAGE_V   17.2f
#elif BATTERY_TYPE == BATTERY_LIPO_5S
  #define VBAT_WARN_V          17.5f
  #define VBAT_CUTOFF_V        16.5f
  #define VBAT_OVERVOLTAGE_V   21.5f
#elif BATTERY_TYPE == BATTERY_LIPO_6S
  #define VBAT_WARN_V          21.0f
  #define VBAT_CUTOFF_V        19.8f
  #define VBAT_OVERVOLTAGE_V   24.0f
#elif BATTERY_TYPE == BATTERY_CUSTOM
  #define VBAT_WARN_V          10.5f
  #define VBAT_CUTOFF_V        10.0f
  #define VBAT_OVERVOLTAGE_V   16.0f
#else
  #error "Unknown BATTERY_TYPE — see BATTERY_TYPE options in config.h"
#endif

#define VBAT_LOW_THRESHOLD  VBAT_WARN_V

#define VBAT_MIN_PRESENT_V      2.0f
#define VSERVO_MIN_PRESENT_V    4.0f

#define VBAT_DIVIDER_R1         50000.0f
#define VBAT_DIVIDER_R2         10000.0f
#define VBAT_DIVIDER_RATIO      ((VBAT_DIVIDER_R1 + VBAT_DIVIDER_R2) / VBAT_DIVIDER_R2)

#define V5_DIVIDER_RATIO        2.0f
#define VSERVO_DIVIDER_RATIO    3.0f

#define ADC_VREF                5.0f
#define ADC_RESOLUTION          1024

#define NEOPIXEL_COUNT          1
#define NEOPIXEL_BRIGHTNESS     128

#define PIN_ST1_LIMIT           PIN_LIM1
#define PIN_M1_LIMIT            PIN_LIM5
#define LIMIT_ACTIVE_LOW        1

#define DEBUG_PINS_ENABLED      0

#if DEBUG_PINS_ENABLED
  #define DEBUG_PIN_ENCODER_ISR   A7
  #define DEBUG_PIN_STEPPER_ISR   A8
  #define DEBUG_PIN_UART_LATE     A9
  #define DEBUG_PIN_PID_LOOP      A10

  #define DEBUG_PIN_UART_TASK     A11
  #define DEBUG_PIN_UART_RX       A12
  #define DEBUG_PIN_UART_TX       A13
#endif

#if (ENCODER_1_MODE != ENCODER_2X && ENCODER_1_MODE != ENCODER_4X)
  #error "ENCODER_1_MODE must be ENCODER_2X or ENCODER_4X"
#endif

#if (ENCODER_2_MODE != ENCODER_2X && ENCODER_2_MODE != ENCODER_4X)
  #error "ENCODER_2_MODE must be ENCODER_2X or ENCODER_4X"
#endif

#if (ENCODER_3_MODE != ENCODER_2X && ENCODER_3_MODE != ENCODER_4X)
  #error "ENCODER_3_MODE must be ENCODER_2X or ENCODER_4X"
#endif

#if (ENCODER_4_MODE != ENCODER_2X && ENCODER_4_MODE != ENCODER_4X)
  #error "ENCODER_4_MODE must be ENCODER_2X or ENCODER_4X"
#endif

#if (DEBUG_REPORT_VERBOSE != 0 && DEBUG_REPORT_VERBOSE != 1)
  #error "DEBUG_REPORT_VERBOSE must be 0 or 1"
#endif

#if DEBUG_REPORT_VERBOSE && (STATUS_REPORT_HZ < 1)
  #error "STATUS_REPORT_HZ must be >= 1 when DEBUG_REPORT_VERBOSE=1"
#endif
#endif
