#ifndef MOTOR_HARDWARE_H
#define MOTOR_HARDWARE_H

#include <Arduino.h>

class MotorHardware {
public:
  static void activateBrakes();
  static void deactivateBrakes();
  static void initializeMotors();
  static void setMotorSpeed(uint8_t rightSpeed, uint8_t leftSpeed);
};

#endif // MOTOR_HARDWARE_H