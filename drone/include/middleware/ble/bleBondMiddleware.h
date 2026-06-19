#ifndef BLE_BOND_MIDDLEWARE_H
#define BLE_BOND_MIDDLEWARE_H

#include <Arduino.h>
#include <NimBLEDevice.h>

class BLEBondMiddleware {

public:
  static String getClientAddress();
  static uint16_t getClientConnectionId();
  static void saveClientAddress(const NimBLEAddress &address, uint16_t connId);
  static void deleteClientAddress();
  static bool checkIfBondedDeviceExists();
  static bool isCurrentlyBonded();
  static void printBondInformation();
  static void sendErrorCodeToClient(NimBLEServer *pServer,
                                    const char *serviceUUID,
                                    const char *errorCharacteristicUUID,
                                    uint8_t errorCode);
};

#endif // BLE_BOND_MIDDLEWARE_H