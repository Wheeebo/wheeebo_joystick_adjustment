#include "remote/include/hardware/serialHardware.h"
#include <Arduino.h>

// In hardware/SerialHardware.cpp
void SerialHardware::initializeSerialConnection() {
  Serial.begin(115200);
  delay(100); // Delay for serial monitor to connect
  Serial.println("Booting up...");
}