#ifndef VIBRATION_HARDWARE_H
#define VIBRATION_HARDWARE_H

#include <Arduino.h>

class VibrationHardware {
public:
  static void InitializingVibration();
  static void InitializingRetryVibration();
  static void ChargingVibration();
  static void DisconnectedVibration();
  static void BondedAnimation();
  static void DyingAnimation();
};

#endif // VIBRATION_HARDWARE_H