#ifndef CONSTANTS_H
#define CONSTANTS_H

//-------------------------------------------------------
// #define DEVICE_NAME_TX "ESP32_S15"  // Remote Controller Side Device Name
// #define DEVICE_NAME_RX "ESP32_R15"  // Wheeebo Side Device Name
//-------------------------------------------------------
//-------------------------------------------------------
#define DEVICE_NAME_TX "ESP32_SXXX" // Remote Controller Side Device Name
#define DEVICE_NAME_RX "ESP32_RXXX" // Wheeebo Side Device Name
//-------------------------------------------------------

// Preferences key to save MAC address
#define PREFERENCE_KEY "paired_device_mac"

// #define INTERVAL_TIME 100  // PWM Values Setting Period 100ms
#define INTERVAL_TIME 50 // PWM Values Setting Period 50ms

#define SERIAL_BAUD_RATE 115200
#define DATA_DIGIT 3
#define ERROR_WAIT 1000
#define ERROR_POINT 30
#define WAIT_TIME 100

#define AXIS_X 0
#define AXIS_Y 1
#define AXIS_Z 2

#define ESC_L GPIO_NUM_18
#define ESC_R GPIO_NUM_19

#define CAN_RXD GPIO_NUM_4
#define CAN_TXD GPIO_NUM_5

#define KILL_SW GPIO_NUM_33 // Magnet Switch Input for ver3

#define I2C_SCL GPIO_NUM_22
#define I2C_SDA GPIO_NUM_21
#define I2C_DEFAULT_ADDRESS 0x00
#define I2C_MCT8329A_RIGHT_ADDRESS 0x61
#define I2C_MCT8329A_LEFT_ADDRESS 0x60

#define GATE_DRIVER_FAULT_STATUS 0x000000E0
#define CONTROLLER_FAULT_STATUS 0x000000E2
#define SYS_STATUS1_ADDR 0x000000E4
#define ALGO_CTRL1_ADDRESS 0x000000E6
#define SYS_STATUS2_ADDR 0x000000EA
#define SYS_STATUS3_ADDR 0x000000EC
#define MOTOR_SPEED_PU_ADDR 0x5CE
#define DC_BUS_POWER_PU_ADDR 0x714
#define DEVICE_CTRL_ADDR 0xE8

#define INA_1 GPIO_NUM_34
#define INA_2 GPIO_NUM_35
#define THERMISTOR GPIO_NUM_13

#define POWER_BUTTON GPIO_NUM_16
#define SW_2 GPIO_NUM_17

#define LED_3 GPIO_NUM_25
#define LED_4 GPIO_NUM_26

#define nFAULT_ESC_L GPIO_NUM_36
#define nFAULT_ESC_R GPIO_NUM_39
#define DRVOFF_ESC_LR GPIO_NUM_32
#define BRAKE_ESC_LR GPIO_NUM_15
#define DIR_R GPIO_NUM_14
#define DIR_L GPIO_NUM_12

#define PAIRING_BUTTON GPIO_NUM_27

#define DATA_LOST_SAFTY_TIME                                                   \
  1000 // Shift to disconnection mode if signal does not come in for a certain
       // period of 1000ms

// #if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
// #error Bluetooth is not enabled! Please run `make menuconfig` to and enable
// it #endif

// #if !defined(CONFIG_BT_SPP_ENABLED)
// #error Serial Bluetooth not available or not enabled. It is only available
// for the ESP32 chip. #endif

#define TIMEOUT 1000 // Watchdog timer timeout time ms

#endif // CONSTANTS_H