#ifndef BLE_SETUP_MIDDLEWARE_H
#define BLE_SETUP_MIDDLEWARE_H

#include <NimBLEDevice.h>

class BLESetupMiddleware {
public:
  static void initializeBLEDevice(NimBLEClient *&pClient);
};

#endif // BLE_SETUP_MIDDLEWARE_H