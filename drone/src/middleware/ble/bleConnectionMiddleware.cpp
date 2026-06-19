
#include "drone/include/middleware/ble/bleConnectionMiddleware.h"

void BLEConnectionMiddleware::stopAdvertising() {
  Serial.println("Stopping advertising");
  NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->stop();
}

void BLEConnectionMiddleware::startAdvertising(const char *serviceUUID) {
  Serial.println("Starting advertising");
  NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(serviceUUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  pAdvertising->start();
}
