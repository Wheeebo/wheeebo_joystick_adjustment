#include "remote/include/hardware/wakeupHardware.h"
#include "remote/include/hardware/powerHardware.h"
#include "remote/include/application/remoteStateMachine.h"
#include <Arduino.h>

// In hardware/WakeupHardware.cpp
void WakeupHardware::checkWakeupCause(const std::function<void()> &callback) {
  Serial.printf("battery: %s\n", String(PowerHardware::getRemoteBatterySOC()) + "%");

  esp_sleep_wakeup_cause_t wakeup_reason;
  wakeup_reason = esp_sleep_get_wakeup_cause();
  switch (wakeup_reason) {
  case ESP_SLEEP_WAKEUP_EXT0:
    Serial.printf("パワーボタン割り込み(RTC_IO)で起動\n");
    delay(500); // Debounce delay
    callback();
    break;
  case ESP_SLEEP_WAKEUP_EXT1:
    Serial.printf("外部割り込み(RTC_CNTL)で起動 IO=%llX\n",
                  esp_sleep_get_ext1_wakeup_status());

    RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
    break;
  case ESP_SLEEP_WAKEUP_TIMER:
    Serial.printf("タイマー割り込みで起動\n");
    callback();
    //RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
    break;
  case ESP_SLEEP_WAKEUP_TOUCHPAD:
    Serial.printf("タッチ割り込みで起動 PAD=%d\n",
                  esp_sleep_get_touchpad_wakeup_status());
    RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
    break;
  case ESP_SLEEP_WAKEUP_ULP:
    Serial.printf("ULPプログラムで起動\n");
    RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
    break;
  case ESP_SLEEP_WAKEUP_GPIO:
    Serial.printf("ライトスリープからGPIO割り込みで起動\n");
    RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
    break;
  case ESP_SLEEP_WAKEUP_UART:
    Serial.printf("ライトスリープからUART割り込みで起動\n");
    RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
    break;
  default:
    Serial.printf("スリープ以外からの起動\n");
    RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
    break;
  }
}