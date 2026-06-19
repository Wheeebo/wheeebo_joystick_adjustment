#include "remote/include/hardware/ledHardware.h"
#include "remote/include/application/remoteStateMachine.h"
#include "remote/include/constants.h"

void LEDHardware::InitializingAnimation() {
  // Animation to initialize the remote

  digitalWrite(LED_B1, LOW);
  digitalWrite(LED_B2, LOW);
  digitalWrite(LED_B3, LOW);
  delay(150);
  digitalWrite(LED_B1, HIGH);
  delay(150);
  digitalWrite(LED_B2, HIGH);
  delay(150);
  digitalWrite(LED_B3, HIGH);
}

void LEDHardware::ChargingAnimation(int8_t batterySOC) {
  // Code to animate the LED while charging

  if (batterySOC < 95) {
    // Update LED status based on battery value
    bool led1 = batterySOC > 0 && batterySOC <= BAT_LED1_PERCENT;
    bool led2 = batterySOC > BAT_LED1_PERCENT && batterySOC <= BAT_LED2_PERCENT;
    bool led3 = batterySOC > BAT_LED2_PERCENT;

    if (led3) {
      digitalWrite(LED_B1, HIGH);
      digitalWrite(LED_B2, HIGH);
      digitalWrite(LED_B3, HIGH);
      delay(500);
      digitalWrite(LED_B3, LOW);
      delay(300);
    } else if (led2) {
      digitalWrite(LED_B1, HIGH);
      digitalWrite(LED_B2, HIGH);
      digitalWrite(LED_B3, LOW);
      delay(500);
      digitalWrite(LED_B2, LOW);
      delay(300);
    } else if (led1) {
      digitalWrite(LED_B1, HIGH);
      digitalWrite(LED_B2, LOW);
      digitalWrite(LED_B3, LOW);
      delay(500);
      digitalWrite(LED_B1, LOW);
      delay(300);
    }

  } else {
    digitalWrite(LED_B1, HIGH);
    digitalWrite(LED_B2, HIGH);
    digitalWrite(LED_B3, HIGH);

    Serial.println("Charging Completed.");
  }
}

unsigned long previousTimeLowRemoteBatteryAnimation = 0;
const long intervalLowRemoteBatteryAnimation = 300;

void LEDHardware::LowRemoteBatteryAnimation(int8_t batterySOC) {
  unsigned long currentMillis = millis();

  if (currentMillis - previousTimeLowRemoteBatteryAnimation >=
      intervalLowRemoteBatteryAnimation) {
    previousTimeLowRemoteBatteryAnimation += intervalLowRemoteBatteryAnimation;
    if (digitalRead(LED_ERR)) {
      digitalWrite(LED_ERR, LOW);
    } else {
      Serial.println("ERROR Low remote battery alert");
      digitalWrite(LED_ERR, HIGH);
    }
  }
}

void LEDHardware::ScanningAnimation() {
  Serial.println("Scanning...");
  digitalWrite(LED_B1, HIGH);
  digitalWrite(LED_B2, HIGH);
  digitalWrite(LED_B3, HIGH);
  digitalWrite(LED_ERR, HIGH);
}

void LEDHardware::ConnectingAnimation() {
  // Code to animate the LED while connecting
}

void LEDHardware::ConnectedAnimation() {
  // Code to animate the LED when connected
  digitalWrite(LED_B1, HIGH);
  digitalWrite(LED_B2, HIGH);
  digitalWrite(LED_B3, HIGH);
  digitalWrite(LED_ERR, LOW);
  delay(150);
  digitalWrite(LED_B1, LOW);
  digitalWrite(LED_B2, LOW);
  digitalWrite(LED_B3, LOW);
  delay(150);
  digitalWrite(LED_B1, HIGH);
  digitalWrite(LED_B2, HIGH);
  digitalWrite(LED_B3, HIGH);
  delay(150);
  digitalWrite(LED_B1, LOW);
  digitalWrite(LED_B2, LOW);
  digitalWrite(LED_B3, LOW);
  delay(150);
  digitalWrite(LED_B1, HIGH);
  digitalWrite(LED_B2, HIGH);
  digitalWrite(LED_B3, HIGH);
}

void LEDHardware::DisconnectedAnimation() {
  // Code to animate the LED when disconnected
  Serial.println("Disconnected.");
  digitalWrite(LED_B1, LOW);
  digitalWrite(LED_B2, LOW);
  digitalWrite(LED_B3, LOW);

  digitalWrite(LED_ERR, HIGH);
  delay(150);
  digitalWrite(LED_ERR, LOW);
  delay(150);
  digitalWrite(LED_ERR, HIGH);
  delay(150);
  digitalWrite(LED_ERR, LOW);
  delay(150);
  digitalWrite(LED_ERR, HIGH);
  delay(150);
  digitalWrite(LED_ERR, LOW);
  delay(150);
  digitalWrite(LED_ERR, HIGH);
  delay(1000);
}

unsigned long previousTimeBondedAnimation = 0;
const long intervalBondedAnimation = 500;

void LEDHardware::BondedAnimation(uint16_t batterySOC) {
  // Code to animate the LED when bonded

  // If the battery is above 20%, the LEDs will show the battery level of the
  // drone. If the battery is below 20%, the first LED will blink.

  if (batterySOC > Main_BAT_LED1_PERCENT) {
    // Update LED status based on battery value
    bool led1 = batterySOC > Main_BAT_LED1_PERCENT;
    bool led2 = batterySOC > Main_BAT_LED2_PERCENT;
    bool led3 = batterySOC > Main_BAT_LED3_PERCENT;

    // Turn LEDs on
    digitalWrite(LED_B1, led1 ? HIGH : LOW);
    digitalWrite(LED_B2, led2 ? HIGH : LOW);
    digitalWrite(LED_B3, led3 ? HIGH : LOW);
  } else {

    digitalWrite(LED_B2, LOW);
    digitalWrite(LED_B3, LOW);

    unsigned long currentMillis = millis();

    if (currentMillis - previousTimeBondedAnimation >=
        intervalBondedAnimation) {
      previousTimeBondedAnimation += intervalBondedAnimation;

      if (digitalRead(LED_B1) == LOW) {
        digitalWrite(LED_B1, HIGH);
      } else {
        digitalWrite(LED_B1, LOW);
      }
    }
  }
}