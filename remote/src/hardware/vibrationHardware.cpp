#include "remote/include/hardware/vibrationHardware.h"
#include "remote/include/constants.h"

void VibrationHardware::InitializingVibration() {
  digitalWrite(VIBRATION, HIGH);
  delay(150);

  digitalWrite(VIBRATION, LOW);
  delay(150);
}

void VibrationHardware::InitializingRetryVibration() {
  digitalWrite(VIBRATION, HIGH);
  delay(50);

  digitalWrite(VIBRATION, LOW);
  delay(50);
}

void VibrationHardware::ChargingVibration() {

  digitalWrite(VIBRATION, HIGH);
  delay(80);
  digitalWrite(VIBRATION, LOW);
  delay(50);
  digitalWrite(VIBRATION, HIGH);
  delay(50);
  digitalWrite(VIBRATION, LOW);
  delay(50);
  digitalWrite(VIBRATION, HIGH);
  delay(30);
  digitalWrite(VIBRATION, LOW);
  delay(50);
}

void VibrationHardware::DisconnectedVibration() {

  digitalWrite(VIBRATION, HIGH);
  delay(50);
  digitalWrite(VIBRATION, LOW);
  delay(50);
  digitalWrite(VIBRATION, HIGH);
  delay(50);
  digitalWrite(VIBRATION, LOW);
  delay(50);
}

void VibrationHardware::BondedAnimation() {

  digitalWrite(VIBRATION, HIGH);
  delay(50);
  digitalWrite(VIBRATION, LOW);
  delay(50);
  digitalWrite(VIBRATION, HIGH);
  delay(50);
  digitalWrite(VIBRATION, LOW);
  delay(50);
}

void VibrationHardware::DyingAnimation() {
  digitalWrite(VIBRATION, HIGH);
  delay(600);
  digitalWrite(VIBRATION, LOW);
  delay(600);
}