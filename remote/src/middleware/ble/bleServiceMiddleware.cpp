#include "remote/include/middleware/ble/bleServiceMiddleware.h"
#include "constants/ble/pairingCodes.h"
#include "remote/include/application/remoteStateMachine.h"

void BLEServiceMiddleware::retrieveService(NimBLEClient *&pClient,
                                           const char *serviceUUID) {
  NimBLERemoteService *pService = pClient->getService(serviceUUID);
  if (pService == nullptr) {
    Serial.println("Failed to find service.");
    RemoteStateMachine::handleEvent(RemoteEvent::SERVICE_REFUSED);
  }
  Serial.println("Service found.");
  RemoteStateMachine::handleEvent(RemoteEvent::SERVICE_FOUND);
}

bool BLEServiceMiddleware::retrieveCharacteristic(
    NimBLERemoteCharacteristic *&pCharacteristic, NimBLEClient *&pClient,
    const char *serviceUUID, const char *characteristicUUID) {

  // Message Characteristic Init
  pCharacteristic =
      pClient->getService(serviceUUID)->getCharacteristic(characteristicUUID);
  if (pCharacteristic == nullptr) {
    Serial.println("Failed to find characteristic.");
    return false;
  }

  Serial.println("Characteristic found, ready to send messages.");
  return true;
}

bool BLEServiceMiddleware::subscribeCharacteristicToIndications(
    NimBLERemoteCharacteristic *&pCharacteristic,
    void (*notifyCallback)(NimBLERemoteCharacteristic *, uint8_t *, size_t,
                           bool)) {
  if (pCharacteristic->canIndicate()) {

    if (!pCharacteristic->subscribe(false, notifyCallback)) {
      Serial.println("Subscription failed.");
      return false;
    }
  } else {
    Serial.println("The characteristic does not support notifications");
    return false;
  }
  return true;
}

bool BLEServiceMiddleware::subscribeCharacteristicToNotifications(
    NimBLERemoteCharacteristic *&pCharacteristic,
    void (*notifyCallback)(NimBLERemoteCharacteristic *, uint8_t *, size_t,
                           bool)) {
  if (pCharacteristic->canNotify()) {

    if (!pCharacteristic->subscribe(true, notifyCallback)) {
      Serial.println("Subscription failed.");
      return false;
    }
  } else {
    Serial.println("The characteristic does not support notifications");
    return false;
  }
  return true;
}
void BLEServiceMiddleware::sendMessage(NimBLEClient *pClient,
                                       const char *serviceUUID,
                                       const char *characteristicUUID,
                                       const std::string &message) {
  if (!pClient || !pClient->isConnected()) {
    Serial.println("Not connected to a server");
    return;
  }

  // Discover the service
  auto pSvc = pClient->getService(serviceUUID);
  if (pSvc == nullptr) {
    Serial.println("Failed to find service");
    return;
  }

  // Discover the characteristic
  auto pChar = pSvc->getCharacteristic(characteristicUUID);
  if (pChar == nullptr) {
    Serial.println("Failed to find characteristic");
    return;
  }

  // Write the message to the characteristic
  if (pChar->canWrite()) {
    if (pChar->writeValue(message)) {
      Serial.println("Message sent successfully");
    } else {
      Serial.println("Failed to send message");
    }
  } else {
    Serial.println("Characteristic does not support writing");
  }
}
