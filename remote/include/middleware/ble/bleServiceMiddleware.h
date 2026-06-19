#ifndef BLE_SERVICE_MIDDLEWARE_H
#define BLE_SERVICE_MIDDLEWARE_H

#include <NimBLEDevice.h>

class BLEServiceMiddleware {
public:
  static void retrieveService(NimBLEClient *&pClient, const char *serviceUUID);
  static bool
  retrieveCharacteristic(NimBLERemoteCharacteristic *&pCharacteristic,
                         NimBLEClient *&pClient, const char *serviceUUID,
                         const char *characteristicUUID);
  static bool subscribeCharacteristicToIndications(
      NimBLERemoteCharacteristic *&pCharacteristic,
      void (*notifyCallback)(NimBLERemoteCharacteristic *, uint8_t *, size_t,
                             bool));
  static bool subscribeCharacteristicToNotifications(
      NimBLERemoteCharacteristic *&pCharacteristic,
      void (*notifyCallback)(NimBLERemoteCharacteristic *, uint8_t *, size_t,
                             bool));
  static void sendMessage(NimBLEClient *pClient, const char *serviceUUID,
                          const char *characteristicUUID,
                          const std::string &message);
};

#endif // BLE_SERVICE_MIDDLEWARE_H