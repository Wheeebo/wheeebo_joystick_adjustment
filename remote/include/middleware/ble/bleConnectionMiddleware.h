#ifndef BLE_CONNECTION_MIDDLEWARE_H
#define BLE_CONNECTION_MIDDLEWARE_H

#include <NimBLEDevice.h>

class BLEConnectionMiddleware {
public:
  static NimBLEAdvertisedDevice scanForClosestServer(const char *serviceUUID);
  static bool connectToServer(NimBLEClient *&client, const char *serviceUUID,
                              const char *characteristicUUID);
  static void notConnected();
  static void notConnectedSleep();
  static void reconnectToServer(NimBLEClient *&pClient);
  static void scanForServer(const char *serviceUUID);
};
#endif // BLE_CONNECTION_MIDDLEWARE_H