#include "remote/include/constants.h"
#include "remote/include/hardware/pinHardware.h"
#include <Arduino.h>

#define JOYSTICK_PRESS GPIO_NUM_16
#define POWER_BUTTON GPIO_NUM_36

void PinHardware::initializePins() {
  // IO Settings
  pinMode(STICK_X, ANALOG);
  pinMode(STICK_Y, ANALOG);
  pinMode(STICK_P, INPUT_PULLUP); // Set the button pin as input
  pinMode(STAT1, INPUT);
  pinMode(STAT2, INPUT);
  pinMode(PG, INPUT);
  pinMode(VIBRATION, OUTPUT);
  pinMode(LED_B1, OUTPUT);
  pinMode(LED_B2, OUTPUT);
  pinMode(LED_B3, OUTPUT);
  pinMode(LED_ERR, OUTPUT);
  pinMode(POWER_BUTTON, INPUT); // Set the power button pin as input
  pinMode(V_BAT, ANALOG);
  // analogSetAttenuation(ADC_6db);
  analogSetAttenuation(
      ADC_11db); // Due to the voltage range of 3.3V on the Joystick side
}