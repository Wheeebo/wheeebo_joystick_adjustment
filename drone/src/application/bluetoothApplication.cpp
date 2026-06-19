#include "drone/include/application/bluetoothApplication.h"
#include "constants/ble/PairingCodes.h"
#include "constants/ble/uuids.h"
#include "drone/include/application/mainStateMachine.h"
#include "drone/include/middleware/ble/bleBondMiddleware.h"
#include "drone/include/middleware/ble/bleConnectionMiddleware.h"
#include "drone/include/middleware/ble/bleSetupMiddleware.h"

NimBLEServer *pServer = nullptr;
NimBLECharacteristic *pCharacteristic = nullptr;
NimBLECharacteristic *pErrorCharacteristic = nullptr;

const char *serviceUUID = UUIDs::serviceUUID;
const char *characteristicUUID = UUIDs::characteristicUUID;
const char *errorCharacteristicUUID = UUIDs::errorCharacteristicUUID;

void BluetoothApplication::initializeBLEServer() {
  BLESetupMiddleware::initializeBLEDevice();
  BLESetupMiddleware::initializeBLEServer(
      pServer, pCharacteristic, pErrorCharacteristic, serviceUUID,
      characteristicUUID, errorCharacteristicUUID);
}

void BluetoothApplication::saveClientAddress(const NimBLEAddress &address,
                                             uint16_t connId) {
  BLEBondMiddleware::saveClientAddress(address, connId);
}

void BluetoothApplication::enterPairingMode() {
  BLEConnectionMiddleware::startAdvertising(serviceUUID);
}

void BluetoothApplication::sendRefreshBondedDeviceMessageToClient() {
  BLEBondMiddleware::sendErrorCodeToClient(
      pServer, serviceUUID, errorCharacteristicUUID,
      PairingCodes::disconnectCurrentlyPairedBond);
}

void BluetoothApplication::disconnectClient() {
  BLESetupMiddleware::disconnectClient(pServer);
}

void BluetoothApplication::sendMessageToClient(const DroneDebugData data) {

  std::vector<uint8_t> buffer = serializeDataToServer(data);

  pCharacteristic->setValue(buffer);
  pCharacteristic->notify();
}

std::vector<uint8_t>
BluetoothApplication::serializeDataToServer(const DroneDebugData &data) {
  std::vector<uint8_t> buffer;

  // Add byte-sized members directly
  buffer.push_back(data.mt1_val);
  buffer.push_back(data.mt2_val);
  buffer.push_back(data.motorSpeed8bit_R);
  buffer.push_back(data.motorSpeed8bit_L);
  buffer.push_back(data.current_INA_1_byte);
  buffer.push_back(data.current_INA_2_byte);
  buffer.push_back(data.thermistor_value_byte);
  buffer.push_back(data.Battery_Current_byte);

  // For the uint16_t member, split it into two bytes and add to buffer
  buffer.push_back(data.Battery_SOC & 0xFF);        // Lower byte
  buffer.push_back((data.Battery_SOC >> 8) & 0xFF); // Upper byte

  return buffer;
}

void BluetoothApplication::sendPairingMessageToClient(const int pairingCode) {
  Serial.println("Reporting error to client: " + String(pairingCode));
  pErrorCharacteristic->setValue(pairingCode);
  // Send indication instead of notification
  pErrorCharacteristic->notify(false);
}