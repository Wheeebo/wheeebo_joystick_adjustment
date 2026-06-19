/*
 *  Board Manager ESP32 Arduino 1.0.6
 *
 https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json

  Board: -> Generic ESP32 Dev Module
  Upload Speed: -> 921600
  CPU Frequency: -> 240 MHz(WiFi/BT)
  Flash Frequency: -> 80 MHz
  Flash Mode: -> QIO
  Flash Size: -> 4MB (32Mb)
  Partition Scheme: -> Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)
  Core Debug Level: -> None
  PSRAM: -> Disabled
*/
#include <Arduino.h>
#include <constants.h>

#include "remote/include/application/remoteStateMachine.h"
#include "remote/include/hardware/powerHardware.h"
#include <NimBLEDevice.h>

int8_t batt_val;          // for Remote Controller Battery SOC
uint8_t Main_Battery_SOC; // for Main Battery SOC
void Battery_SOC_calculation();

// Battery Voltage - ADC Range
// 12bit ADC = 4096 @3.3V
// Vbatt = 3.0 - 4.2V  ->  Vadc = 1.5 - 2.1V
// Battery Voltage Range = 1.5 - 2.1V  ->  1861 - 2606

hw_timer_t *timer = NULL;

void IRAM_ATTR resetModule() // Watchdog timer
{
  ets_printf("Watchdog Timeout Reboot\n");
  esp_restart();
}

unsigned long loop100milliseconds = 0;
volatile bool shouldLoop = true;
void lowBatteryAlert(void *pvParameters);

void setup() {
  PowerHardware::setBatterySOC();
  if(PowerHardware::remoteShouldRecharge()) {
    xTaskCreatePinnedToCore(lowBatteryAlert, "lowBatteryAlert", 8192, NULL, 1, NULL, 0);
  }
  RemoteStateMachine::initialize();
  shouldLoop = false;

  // Watchdog timer settings
  // randomSeed(millis());
  timer = timerBegin(0, 800, true);                // timer 0, div 800
  timerAttachInterrupt(timer, &resetModule, true); // attach callback
  timerAlarmWrite(timer, TIMEOUT * 1000, false);   // set time in us
  timerAlarmEnable(timer);                         // enable interrupt
}

void loop() {
  // Watchdog timer set
  timerWrite(timer, 0); // reset timer (feed watchdog)

  RemoteStateMachine::manageStateActions();

  // 1sec cycle task
  if (loop100milliseconds < millis()) {

    PowerHardware::setBatterySOC();
    if (RemoteStateMachine::getCurrentState() != RemoteState::CHARGING) {

      RemoteStateMachine::checkButtonPress();
      RemoteStateMachine::checkRemoteBattery();
    }

    loop100milliseconds = millis() + 100;
  }
}

void lowBatteryAlert(void *pvParameters) {
    while(shouldLoop) {
      // Code to animate the LED when connected
      digitalWrite(LED_ERR, HIGH);
      delay(300);
      // Code to animate the LED when connected
      digitalWrite(LED_ERR, LOW);
      delay(300);
    }
}
