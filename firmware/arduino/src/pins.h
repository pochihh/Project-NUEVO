#ifndef PINS_H
#define PINS_H

#define PIN_USB_RX              0
#define PIN_USB_TX              1

#define PIN_RPI_TX              16
#define PIN_RPI_RX              17

#define PIN_I2C_SDA             20
#define PIN_I2C_SCL             21

#define PIN_M1_EN               6
#define PIN_M1_IN1              8
#define PIN_M1_IN2              43
#define PIN_M1_ENC_A            2
#define PIN_M1_ENC_B            3
#define PIN_M1_CT               A3

#define PIN_M2_EN               7
#define PIN_M2_IN1              4
#define PIN_M2_IN2              30
#define PIN_M2_ENC_A            18
#define PIN_M2_ENC_B            19
#define PIN_M2_CT               A4

#define PIN_M3_EN               9
#define PIN_M3_IN1              34
#define PIN_M3_IN2              35
#define PIN_M3_ENC_A            A14
#define PIN_M3_ENC_B            A15
#define PIN_M3_CT               A5

#define PIN_M4_EN               10
#define PIN_M4_IN1              36
#define PIN_M4_IN2              37
#define PIN_M4_ENC_A            11
#define PIN_M4_ENC_B            12
#define PIN_M4_CT               A6

#define PIN_ST1_STEP            14
#define PIN_ST1_DIR             22
#define PIN_ST1_EN              26

#define PIN_ST2_STEP            15
#define PIN_ST2_DIR             23
#define PIN_ST2_EN              27

#define PIN_ST3_STEP            32
#define PIN_ST3_DIR             24
#define PIN_ST3_EN              28

#define PIN_ST4_STEP            33
#define PIN_ST4_DIR             25
#define PIN_ST4_EN              29

#define PIN_BTN1                38
#define PIN_BTN2                39
#define PIN_BTN3                40
#define PIN_BTN4                41
#define PIN_BTN5                48
#define PIN_BTN6                49
#define PIN_BTN7                50
#define PIN_BTN8                51
#define PIN_BTN9                52
#define PIN_BTN10               53

#define PIN_LIM1                40
#define PIN_LIM2                41
#define PIN_LIM3                48
#define PIN_LIM4                49
#define PIN_LIM5                50
#define PIN_LIM6                51
#define PIN_LIM7                52
#define PIN_LIM8                53

#define PIN_LED_RED             5
#define PIN_LED_GREEN           44
#define PIN_LED_BLUE            45
#define PIN_LED_ORANGE          46
#define PIN_LED_PURPLE          47

#define PIN_NEOPIXEL            42

#define PIN_USER_P13            13
#define PIN_USER_P31            31

#define PIN_VBAT_SENSE          A0
#define PIN_V5_SENSE            A1
#define PIN_VSERVO_SENSE        A2

#define PIN_ANALOG_EXP_1        A7
#define PIN_ANALOG_EXP_2        A8
#define PIN_ANALOG_EXP_3        A9
#define PIN_ANALOG_EXP_4        A10
#define PIN_ANALOG_EXP_5        A11
#define PIN_ANALOG_EXP_6        A12
#define PIN_ANALOG_EXP_7        A13

#define PIN_LED_RED_IS_OC3A
#define LED_RED_OCR      OCR3A
#define LED_RED_ICR      ICR3

#define PIN_M1_EN_IS_OC4A
#define PIN_M1_EN_OCR    OCR4A
#define PIN_M1_EN_ICR    ICR4

#define PIN_M2_EN_IS_OC4B
#define PIN_M2_EN_OCR    OCR4B
#define PIN_M2_EN_ICR    ICR4

#define PIN_M3_EN_IS_OC2B
#define PIN_M3_EN_OCR    OCR2B

#define PIN_M4_EN_IS_OC2A
#define PIN_M4_EN_OCR    OCR2A

const uint8_t BUTTON_PINS[10] = {
  PIN_BTN1, PIN_BTN2, PIN_BTN3, PIN_BTN4, PIN_BTN5,
  PIN_BTN6, PIN_BTN7, PIN_BTN8, PIN_BTN9, PIN_BTN10
};

const uint8_t LIMIT_PINS[8] = {
  PIN_LIM1, PIN_LIM2, PIN_LIM3, PIN_LIM4,
  PIN_LIM5, PIN_LIM6, PIN_LIM7, PIN_LIM8
};

#endif
