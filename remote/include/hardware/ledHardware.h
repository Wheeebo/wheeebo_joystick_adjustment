#ifndef LED_HARDWARE_H
#define LED_HARDWARE_H

#include <Arduino.h>

class LEDHardware {
public:
  static void InitializingAnimation();
  static void ChargingAnimation(int8_t batterySOC);
  static void LowRemoteBatteryAnimation(int8_t batterySOC);
  static void ScanningAnimation();
  static void ConnectingAnimation();
  static void ConnectedAnimation();
  static void DisconnectedAnimation();
  static void BondedAnimation(uint16_t batterySOC);
};

#endif // LED_HARDWARE_H