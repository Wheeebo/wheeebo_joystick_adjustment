#include "remote/include/middleware/joystick/joystickSetupMiddleware.h"
#include "remote/include/constants.h"
#include <Arduino.h>

int JoystickSetupMiddleware::stick_center_offset_x = 0;
int JoystickSetupMiddleware::stick_center_offset_y = 0;

void JoystickSetupMiddleware::initializeJoystick() {

  unsigned long oneSecondCycle = 0;

  // Obtaining correction values to calculate the center of the stick
  stick_center_offset_x =
      128 -
      analogRead(STICK_X) / 16; // Stick Neutral ADC Value = 2048 / 16 = 128
  stick_center_offset_y =
      128 -
      analogRead(STICK_Y) / 16; // Stick Neutral ADC Value = 2048 / 16 = 128
  Serial.print("StickCenter_offset(X): ");
  Serial.println(stick_center_offset_x);
  Serial.print("StickCenter_offset(Y): ");
  Serial.println(stick_center_offset_y);

  // Joystick input prohibited at startup
  if ((stick_center_offset_x > (STICK_VALUE_MOVE2)) ||
      (stick_center_offset_x < (-1 * STICK_VALUE_MOVE2)) ||
      (stick_center_offset_y > (STICK_VALUE_MOVE2)) ||
      (stick_center_offset_y < (-1 * STICK_VALUE_MOVE2))) {
    Serial.println("StickCenter_offset_ERROR");
    // Periodic execution at 1 second intervals
    int LED_count = 6;
    bool LED_state = true;
    while (LED_count > 0) {
      if (oneSecondCycle < millis()) {
        digitalWrite(LED_ERR, LED_state); // Blink ERR_LED
        Serial.println(LED_count);
        LED_count--;
        LED_state = !LED_state;
        oneSecondCycle = millis() + 1000;
      }
    }
    Serial.println("DeepsleepMode...");
    esp_sleep_enable_ext0_wakeup(POWER_BUTTON, LOW);
    // esp_sleep_enable_ext1_wakeup(POWER_BUTTON | STAT1,
    // ESP_EXT1_WAKEUP_ALL_LOW);
    esp_deep_sleep_start();
  }
}

RemoteData JoystickSetupMiddleware::getJoystickInformation() {
  // Obtains information about the value required for transmission
  uint16_t stick_x = analogRead(STICK_X) / 16; // + stick_center_offset_x;
  uint16_t stick_y = analogRead(STICK_Y) / 16; // + stick_center_offset_y;
  uint8_t stick_p = !digitalRead(STICK_P);

  // Correction of stick center (changed to make the median 128)
  stick_x = stick_x + stick_center_offset_x;
  stick_y = stick_y + stick_center_offset_y;

  // Processing when a connection is established
  if (stick_x > 255) {
    stick_x = 255;
  } else if (stick_x < 0) {
    stick_x = 0;
  }
  if (stick_y > 255) {
    stick_y = 255;
  } else if (stick_y < 0) {
    stick_y = 0;
  }

  // JoyStick dead-zone
  if (stick_x < 128 + JOY_CENTER_MARGIN && stick_x > 128 - JOY_CENTER_MARGIN) {
    stick_x = 128;
  }
  if (stick_y < 128 + JOY_CENTER_MARGIN && stick_y > 128 - JOY_CENTER_MARGIN) {
    stick_y = 128;
  }

  RemoteData remoteData(stick_x, stick_y, stick_p);

  return remoteData;
}