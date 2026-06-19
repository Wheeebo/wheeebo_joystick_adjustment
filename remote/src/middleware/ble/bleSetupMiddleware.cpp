#include "remote/include/middleware/ble/bleSetupMiddleware.h"
#include "remote/include/application/remoteStateMachine.h"

class ClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient *pClient) override {
    Serial.println("Connected to server");

    RemoteStateMachine::handleEvent(RemoteEvent::DEVICE_CONNECTED);
  }
  void onDisconnect(NimBLEClient *pClient) override {
    Serial.println("Disconnected from server.");

    RemoteStateMachine::handleEvent(RemoteEvent::REBOOT);
  }
};

void BLESetupMiddleware::initializeBLEDevice(NimBLEClient *&pClient) {
  NimBLEDevice::init("Remote");
 // [weak] N12 N9 N6 N3 N0 P3 P6 P9 [strong]
  NimBLEDevice::setPower(esp_power_level_t::ESP_PWR_LVL_P9);

  pClient = NimBLEDevice::createClient();
  NimBLEDevice::setSecurityAuth(true, true,
                                true); // Bonding, MITM, Secure Connections
  NimBLEDevice::setSecurityIOCap(
      BLE_HS_IO_NO_INPUT_OUTPUT); // Set IO capabilities
  NimBLEDevice::setSecurityInitKey(ESP_BLE_ENC_KEY_MASK |
                                   ESP_BLE_ID_KEY_MASK); // Set initial keys
  NimBLEDevice::setSecurityRespKey(ESP_BLE_ENC_KEY_MASK |
                                   ESP_BLE_ID_KEY_MASK); // Set response keys

  pClient->setConnectTimeout(5);
  pClient->setClientCallbacks(
      new ClientCallbacks(),
      true); // The second parameter indicates whether the callback object
             // should be deleted automatically when no longer needed
}
