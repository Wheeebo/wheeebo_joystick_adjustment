#include "drone/include/hardware/pinManagement.h"
#include "drone/include/constants.h"
#include <Arduino.h>

#define PAIRING_BUTTON GPIO_NUM_27

// In hardware/pinManagement.cpp
void PinManagement::initializePins() {
  pinMode(ESC_L, OUTPUT);
  pinMode(ESC_R, OUTPUT);
  pinMode(KILL_SW, INPUT);
  pinMode(INA_1, ANALOG);
  pinMode(INA_2, ANALOG);
  pinMode(THERMISTOR, ANALOG);
  analogSetAttenuation(ADC_6db);

  pinMode(POWER_BUTTON, INPUT);
  pinMode(SW_2, INPUT);
  pinMode(LED_3, OUTPUT);
  pinMode(LED_4, OUTPUT);

  pinMode(nFAULT_ESC_L, INPUT);
  pinMode(nFAULT_ESC_R, INPUT);
  pinMode(DRVOFF_ESC_LR, OUTPUT);
  pinMode(BRAKE_ESC_LR, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  pinMode(DIR_L, OUTPUT);
  pinMode(PAIRING_BUTTON, INPUT);
  delay(100);

  digitalWrite(DRVOFF_ESC_LR, LOW);
  digitalWrite(BRAKE_ESC_LR, LOW);
  digitalWrite(ESC_L, LOW);
  digitalWrite(ESC_R, LOW);
  digitalWrite(DIR_L, LOW);
  digitalWrite(DIR_R, LOW);
  delay(100);
}