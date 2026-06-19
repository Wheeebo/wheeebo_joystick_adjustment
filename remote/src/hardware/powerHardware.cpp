#include "remote/include/hardware/powerHardware.h"
#include "remote/include/application/remoteStateMachine.h"
#include "remote/include/constants.h"
#include <Arduino.h>

// #define JOYSTICK_PRESS GPIO_NUM_16
#define POWER_BUTTON GPIO_NUM_36

void PowerHardware::enterDeepSleep() {
  Serial.println("Going to deep sleep...");
  delay(500); // Debounce delay

  // Configure wake up source as GPIO button
  esp_sleep_enable_ext0_wakeup(POWER_BUTTON, LOW); // Wake up on low level

  // Go to deep sleep
  esp_deep_sleep_start();
};

void PowerHardware::setBatterySOC() {
  RemoteStateMachine::setBatterySOC(0.1842 * analogRead(V_BAT) - 353.41);
}

int PowerHardware::getRemoteBatterySOC() {
  return RemoteStateMachine::getRemoteBatterySOC();
}

bool PowerHardware::remoteShouldRecharge() {
  return (getRemoteBatterySOC() <= BAT_LED1_PERCENT);
}