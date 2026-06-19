#include "drone/include/middleware/ble/bleSetupMiddleware.h"
#include "constants/ble/PairingCodes.h"
#include "drone/include/application/mainStateMachine.h"
#include "drone/include/constants/ble/ble_connection_flags.h"
#include "drone/include/middleware/ble/bleBondMiddleware.h"

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *pServer, ble_gap_conn_desc *desc) override {

    NimBLEAddress clientAddress = desc->peer_ota_addr;
    uint16_t clientConnectionId = desc->conn_handle;

    MainStateMachine::setConnectedClientAddress(clientAddress);
    MainStateMachine::setConnectedClientConnectionID(clientConnectionId);

    MainStateMachine::handleEvent(DroneEvent::DEVICE_CONNECTED);
  }

  void onDisconnect(NimBLEServer *pServer) override {

    Serial.println("Client Disconnected");

    MainStateMachine::handleEvent(DroneEvent::DEVICE_DISCONNECTED);
  }
};

/** Define a class to handle callbacks for characteristic writes **/
class MessageCharacteristicCallbacks : public NimBLECharacteristicCallbacks {
public:
  void onWrite(NimBLECharacteristic *pCharacteristic) override {
    auto value = pCharacteristic->getValue();

    uint16_t totalDataSize = sizeof(RemoteData::stick_x) +
                             sizeof(RemoteData::stick_y) +
                             sizeof(RemoteData::stick_p);

    // Check for the expected data size directly
    if (value.size() == totalDataSize) {
      RemoteData remoteData = deserialize(
          reinterpret_cast<const uint8_t *>(value.data()), value.size());

      MainStateMachine::setRemoteData(remoteData);
    } else {
      Serial.println("Received data is not the correct size");
    }
  }

private:
  RemoteData deserialize(const uint8_t *buffer, size_t size) {
    RemoteData data;

    if (size == 5) {
      // Directly assign values from buffer to struct members
      data.stick_x = buffer[0] | (buffer[1] << 8);
      data.stick_y = buffer[2] | (buffer[3] << 8);
      data.stick_p = buffer[4];
    }

    return data;
  }
};

class PairingCodeCharacteristicCallbacks
    : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *pErrorCharacteristic) override {

    auto value = pErrorCharacteristic->getValue();

    uint8_t intValue = *value.data();

    MainStateMachine::setClientHasStoredBondInformation(intValue);
    MainStateMachine::handleEvent(DroneEvent::DEVICE_CONNECTED);
  }
};

void BLESetupMiddleware::disconnectClient(NimBLEServer *&pServer) {
  Serial.println("Disconnecting client");

  bool validClient = false;
  uint16_t clientConnectionId = BLEBondMiddleware::getClientConnectionId();

  std::vector<uint16_t> connectionIDs = pServer->getPeerDevices();
  for (uint16_t id : connectionIDs) {
    if (id == clientConnectionId) {
      validClient = true;
      break;
    }
  }

  if (validClient) {
    pServer->disconnect(clientConnectionId, BLE_ERR_REM_USER_CONN_TERM);
  } else {
    Serial.println("Invalid or disconnected client ID");
  }

  // String storedAddress = BLEBondMiddleware::getClientAddress();

  // Serial.println("Stored address: " + storedAddress);

  // Serial.println("Client list size: " + NimBLEDevice::getClientListSize());

  // NimBLEClient *client = NimBLEDevice::getClientByPeerAddress(
  //     NimBLEAddress(storedAddress.c_str()));
  // if (client) {
  //   client->disconnect();
  // } else {
  //   Serial.println("Client not found with address: " + storedAddress);
  // }
}

void BLESetupMiddleware::initializeBLEServer(
    NimBLEServer *&pServer, NimBLECharacteristic *&pCharacteristic,
    NimBLECharacteristic *&pErrorCharacteristic, const char *serviceUUID,
    const char *characteristicUUID, const char *errorCharacteristicUUID) {
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  NimBLEService *pService = pServer->createService(serviceUUID);
  pCharacteristic = pService->createCharacteristic(
      characteristicUUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY);

  pCharacteristic->setCallbacks(new MessageCharacteristicCallbacks());

  pErrorCharacteristic = pService->createCharacteristic(
      errorCharacteristicUUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
                                   NIMBLE_PROPERTY::INDICATE);
  pErrorCharacteristic->setCallbacks(new PairingCodeCharacteristicCallbacks());

  pService->start();
}
void BLESetupMiddleware::initializeBLEDevice() {
  NimBLEDevice::init("Drone");
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  NimBLEDevice::setSecurityInitKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  NimBLEDevice::setSecurityRespKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
}