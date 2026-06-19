#include "remote/include/application/bluetoothApplication.h"
#include "constants/ble/pairingCodes.h"
#include "constants/ble/uuids.h"
#include "remote/include/application/remoteStateMachine.h"
#include "remote/include/constants.h"
#include "remote/include/middleware/ble/bleBondMiddleware.h"
#include "remote/include/middleware/ble/bleConnectionMiddleware.h"
#include "remote/include/middleware/ble/bleServiceMiddleware.h"
#include "remote/include/middleware/ble/bleSetupMiddleware.h"

NimBLERemoteCharacteristic *pCharacteristic = nullptr;
NimBLERemoteCharacteristic *pErrorCharacteristic = nullptr;
NimBLEClient *pClient = nullptr;

const char *serviceUUID = UUIDs::serviceUUID;
const char *characteristicUUID = UUIDs::characteristicUUID;
const char *errorCharacteristicUUID = UUIDs::errorCharacteristicUUID;

void BluetoothApplication::notifyMessageCallback(
    NimBLERemoteCharacteristic *pRemoteCharacteristic, uint8_t *pData,
    size_t length, bool isNotify) {

  size_t totalSize = 0;
  totalSize += sizeof(DroneDebugData::mt1_val);
  totalSize += sizeof(DroneDebugData::mt2_val);
  totalSize += sizeof(DroneDebugData::motorSpeed8bit_R);
  totalSize += sizeof(DroneDebugData::motorSpeed8bit_L);
  totalSize += sizeof(DroneDebugData::current_INA_1_byte);
  totalSize += sizeof(DroneDebugData::current_INA_2_byte);
  totalSize += sizeof(DroneDebugData::thermistor_value_byte);
  totalSize += sizeof(DroneDebugData::Battery_Current_byte);
  totalSize += sizeof(DroneDebugData::Battery_SOC);

  if (isNotify &&
      length >= totalSize) { // Check for isNotify and sufficient data length
    DroneDebugData deserializedData = deserialize(pData, length);

    RemoteStateMachine::setDroneDebugData(deserializedData);
  }
}

DroneDebugData BluetoothApplication::deserialize(uint8_t *pData,
                                                 size_t length) {
  DroneDebugData data{};

  data.mt1_val = pData[0];
  data.mt2_val = pData[1];
  data.motorSpeed8bit_R = pData[2];
  data.motorSpeed8bit_L = pData[3];
  data.current_INA_1_byte = pData[4];
  data.current_INA_2_byte = pData[5];
  data.thermistor_value_byte = pData[6];
  data.Battery_Current_byte = pData[7];

  // For the 16-bit Battery_SOC, assuming little-endian format
  data.Battery_SOC = pData[8] | (pData[9] << 8);

  return data;
}

void BluetoothApplication::notifyPairingMessageCallback(
    NimBLERemoteCharacteristic *pRemoteErrorCharacteristic, uint8_t *pData,
    size_t length, bool isNotify) {
  if (length >= sizeof(int)) { // Ensure there are enough bytes for an int
    int value;
    memcpy(&value, pData, sizeof(int)); // Copy bytes into an int
    Serial.print("Pairing Code received: ");
    Serial.println(value);

    // Handle the pairing code
    if (value == PairingCodes::disconnectCurrentlyPairedBond) {
      RemoteStateMachine::handleEvent(RemoteEvent::DEVICE_REJECTED);
    } else if (value == PairingCodes::clientAddressMismatch) {
      RemoteStateMachine::handleEvent(RemoteEvent::DEVICE_REJECTED);
    }
  }
}

void BluetoothApplication::initializeBLEDevice() {
  BLESetupMiddleware::initializeBLEDevice(pClient);
}

void BluetoothApplication::reconnectToServer() {
  BLEConnectionMiddleware::reconnectToServer(pClient);
}

void BluetoothApplication::scanForServer() {
  BLEConnectionMiddleware::scanForServer(serviceUUID);
}

void BluetoothApplication::connectToServer() {
  BLEConnectionMiddleware::connectToServer(pClient, serviceUUID,
                                           characteristicUUID);
}

void BluetoothApplication::deleteServerAddress() {
  BLEBondMiddleware::deleteServerAddress();
}

String BluetoothApplication::getServerAddress() {
  return BLEBondMiddleware::getServerAddress();
}

void BluetoothApplication::retrieveService() {
  BLEServiceMiddleware::retrieveService(pClient, serviceUUID);
}

void BluetoothApplication::retrieveCharacteristic() {
  bool result = BLEServiceMiddleware::retrieveCharacteristic(
      pCharacteristic, pClient, serviceUUID, characteristicUUID);
  if (result) {
    RemoteStateMachine::handleEvent(RemoteEvent::MSG_CHARACTERISTIC_FOUND);
  } else {
    RemoteStateMachine::handleEvent(RemoteEvent::MSG_CHARACTERISTIC_REFUSED);
  }
}

void BluetoothApplication::retrieveErrorCharacteristic() {
  bool result = BLEServiceMiddleware::retrieveCharacteristic(
      pErrorCharacteristic, pClient, serviceUUID, errorCharacteristicUUID);
  if (result) {
    RemoteStateMachine::handleEvent(RemoteEvent::PAIRING_CHARACTERISTIC_FOUND);
  } else {
    RemoteStateMachine::handleEvent(
        RemoteEvent::PAIRING_CHARACTERISTIC_REFUSED);
  }
}

void BluetoothApplication::subscribeMessageCharacteristicToNotifications() {
  bool result = BLEServiceMiddleware::subscribeCharacteristicToNotifications(
      pCharacteristic, notifyMessageCallback);
  if (!result) {
    RemoteStateMachine::handleEvent(RemoteEvent::MSG_CHARACTERISTIC_REFUSED);
  }
}

void BluetoothApplication::subscribePairingCharacteristicToNotifications() {
  bool results = BLEServiceMiddleware::subscribeCharacteristicToIndications(
      pErrorCharacteristic, notifyPairingMessageCallback);

  if (!results) {
    RemoteStateMachine::handleEvent(
        RemoteEvent::PAIRING_CHARACTERISTIC_REFUSED);
  }
}

void BluetoothApplication::sendDataToServer() {

  RemoteData data = JoystickSetupMiddleware::getJoystickInformation();

  // Serial.println("Sending data to server: " + String(data.stick_x) + ", " +
  //                String(data.stick_y) + ", " + String(data.stick_p));

  std::vector<uint8_t> buffer = serializeDataToServer(data);

  pCharacteristic->writeValue(buffer);
}

std::vector<uint8_t>
BluetoothApplication::serializeDataToServer(const RemoteData &data) {
  std::vector<uint8_t> buffer;

  // Serialize stick_x
  buffer.push_back(data.stick_x & 0xFF);        // Lower byte
  buffer.push_back((data.stick_x >> 8) & 0xFF); // Upper byte

  // Serialize stick_y
  buffer.push_back(data.stick_y & 0xFF);        // Lower byte
  buffer.push_back((data.stick_y >> 8) & 0xFF); // Upper byte

  // Serialize stick_p (already a byte, no need to split)
  buffer.push_back(data.stick_p);

  return buffer;
}

void BluetoothApplication::sendNVSFlagToClient(const bool pairingCode) {
  Serial.println("Writing current NVS value flag to server: " +
                 String(pairingCode));
  pErrorCharacteristic->writeValue(pairingCode);
}

void BluetoothApplication::disconnectServer() { pClient->disconnect();}
int BluetoothApplication::getRssi() {
  if(pClient != nullptr) {
    return pClient->getRssi();
  } else {
    return -9998;
  }
}