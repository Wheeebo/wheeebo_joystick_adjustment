#include "drone/include/hardware/motor_hardware.h"
#include "drone/include/constants.h"

#include <ESP32Servo.h>

static uint16_t minUs = 1100; // ESC PWM Width Min Value
static uint16_t maxUs = 1900; // ESC PWM Width Max Value

Servo esc1;
Servo esc2;

void MotorHardware::activateBrakes() { digitalWrite(BRAKE_ESC_LR, HIGH); }

void MotorHardware::deactivateBrakes() { digitalWrite(BRAKE_ESC_LR, LOW); }

void MotorHardware::initializeMotors() {

  // Servo Initialize
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  esc1.setPeriodHertz(400); // 400Hz servo
  esc2.setPeriodHertz(400); // 400Hz servo
  // esc1.attach(ESC_L, minUs, maxUs);       // ES1
  // esc2.attach(ESC_R, minUs, maxUs);       // ES1
  esc1.attach(ESC_R, minUs, maxUs); // Change L -> R from ES2
  esc2.attach(ESC_L, minUs, maxUs); // Change R -> L from ES2
}

void MotorHardware::setMotorSpeed(uint8_t rightSpeed, uint8_t leftSpeed) {
  esc1.write(rightSpeed); // Right
  esc2.write(leftSpeed);  // Left
}