#ifndef BLE_SETUP_MIDDLEWARE_H
#define BLE_SETUP_MIDDLEWARE_H

#include <NimBLEDevice.h>

struct RemoteData {
  uint16_t stick_x;
  uint16_t stick_y;
  uint8_t stick_p;

  RemoteData() = default;

  RemoteData(uint16_t x, uint16_t y, uint8_t p)
      : stick_x(x), stick_y(y), stick_p(p) {}
};

class BLESetupMiddleware {
public:
  static void initializeBLEServer(NimBLEServer *&pServer,
                                  NimBLECharacteristic *&pCharacteristic,
                                  NimBLECharacteristic *&pErrorCharacteristic,
                                  const char *serviceUUID,
                                  const char *characteristicUUID,
                                  const char *errorCharacteristicUUID);
  static void initializeBLEDevice();
  static void disconnectClient(NimBLEServer *&pServer);
};

#endif // BLE_SETUP_MIDDLEWARE_H