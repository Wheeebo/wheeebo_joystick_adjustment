#ifndef BLE_BOND_MIDDLEWARE_H
#define BLE_BOND_MIDDLEWARE_H

#include <Arduino.h>
#include <NimBLEDevice.h>

class BLEBondMiddleware {

public:
  static String getServerAddress();
  static void saveServerAddress(const NimBLEAddress &address);
  static void deleteServerAddress();
  static bool checkIfBondedDeviceExists();
  static bool isCurrentlyBonded();
  static void printBondInformation();
};

#endif // BLE_BOND_MIDDLEWARE_H