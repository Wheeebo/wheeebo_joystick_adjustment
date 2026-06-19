#ifndef BLE_CONNECTION_MIDDLEWARE_H
#define BLE_CONNECTION_MIDDLEWARE_H

#include <NimBLEDevice.h>

class BLEConnectionMiddleware {
public:
  static void stopAdvertising();
  static void startAdvertising(const char *serviceUUID);
};
#endif // BLE_CONNECTION_MIDDLEWARE_H