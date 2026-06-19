#ifndef CONSTANTS_H
#define CONSTANTS_H

//-------------------------------------------------------
// #define DEVICE_NAME_TX "ESP32_S4"  // Remote Controller Side Device Name
// #define DEVICE_NAME_RX "ESP32_R4"  // Wheeebo Side Device Name
//-------------------------------------------------------
//-------------------------------------------------------
#define DEVICE_NAME_TX "ESP32_SXXX" // Remote Controller Side Device Name
#define DEVICE_NAME_RX "ESP32_RXXX" // Wheeebo Side Device Name
//-------------------------------------------------------

// Preferences key to save MAC address
#define PREFERENCE_KEY "paired_device_mac"

#define SERIAL_BAUD_RATE 115200

#define STICK_X GPIO_NUM_35
#define STICK_Y GPIO_NUM_34
#define STICK_P GPIO_NUM_16

#define V_BAT GPIO_NUM_27
#define STAT1 GPIO_NUM_21
#define STAT2 GPIO_NUM_19
#define PG GPIO_NUM_18

#define VIBRATION GPIO_NUM_22

#define LED_B1 GPIO_NUM_26
#define LED_B2 GPIO_NUM_25
#define LED_B3 GPIO_NUM_33
#define LED_ERR GPIO_NUM_32

#define POWER_BUTTON GPIO_NUM_36

#define INTERVAL_TIME 50 // Transmit Period 50ms
#define DATA_LOST_SAFTY_TIME                                                   \
  5000 // Shift to disconnection mode if signal does not come in for a certain
       // period of 2000ms

#define SLEEP_IDEL_TIME 180 // Sleep timer set value for no operation 180sec
// #define SLEEP_IDEL_TIME 12000       // Sleep timer set value for no operation
// 12000sec
#define STICK_VALUE_MOVE1                                                      \
  128 * 0.1 // Stick value for no-operation determination when start up 10%
            // percent maximum
#define STICK_VALUE_MOVE2                                                      \
  128 * 0.2 // Stick value for no-operation determination when start up 20%
            // percent maximum
#define JOY_CENTER_MARGIN 15 // JoyStick dead-zone

// Joystick Voltage - ADC Range
// 12bit ADC = 4096 @3.3V
// Joystick Range = 0V - 1.65V(Neutral) - 3.3V  ->  0 - 2048(Neutral) - 4096

#define BATT_LOW 10 //  Battery over-discharge prevention (percent)
#define BAT_LED1_PERCENT                                                       \
  20 //  Battery level indicator LED1 lights up Battery level remaining
#define BAT_LED2_PERCENT                                                       \
  40 //  Battery level indicator LED2 lights up Battery level remaining
#define BAT_LED3_PERCENT                                                       \
  60 //  Battery level indicator LED3 lights up Battery level remaining

#define Main_BATT_LOW 0 //  Battery over-discharge prevention (percent)
#define Main_BAT_LED1_PERCENT                                                  \
  20 //  Battery level indicator LED1 lights up Battery level remaining
#define Main_BAT_LED2_PERCENT                                                  \
  30 //  Battery level indicator LED2 lights up Battery level remaining
#define Main_BAT_LED3_PERCENT                                                  \
  60 //  Battery level indicator LED3 lights up Battery level remaining

#define TIMEOUT 10000 // Watchdog timer timeout time ms

#endif // CONSTANTS_H