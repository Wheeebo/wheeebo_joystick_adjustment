#include "remote/include/middleware/ble/bleBondMiddleware.h"
#include "remote/include/middleware/ble/bleServiceMiddleware.h"
#include <Preferences.h>
#include <nvs.h>
#include <nvs_flash.h>

Preferences preferences;

String BLEBondMiddleware::getServerAddress() {

  if (!preferences.begin("Wheeebo_Client", true)) {
    Serial.println("Failed to open NVS.");
    return "";
  } // Start NVS in read-only mode
  String addrStr = "";

  if (preferences.isKey("serverAddress")) {
    addrStr = preferences.getString("serverAddress", "");
  } else {
    Serial.println("ServerAddress not found in NVS.");
  }
  preferences.end();

  if (addrStr.isEmpty()) {
    Serial.println("No bonded device address saved.");
    return "";
  }

  return addrStr;
};

void BLEBondMiddleware::saveServerAddress(const NimBLEAddress &address) {
  preferences.begin("Wheeebo_Client", false); // Start NVS in RW mode
  preferences.putString("serverAddress", address.toString().c_str());
  preferences.end();

  // Serial print the saved device address
  Serial.println("Saved device address to NVS.");
}

void BLEBondMiddleware::deleteServerAddress() {

  if (!preferences.begin("Wheeebo_Client", false)) {
    Serial.println("Failed to open NVS.");
  } // Start NVS in read-only mode

  if (preferences.isKey("serverAddress")) {
    preferences.remove("serverAddress");
    Serial.println("Server address deleted from NVS.");

  } else {
    Serial.println("ServerAddress not found in NVS.");
  }
  preferences.end();
}

bool BLEBondMiddleware::checkIfBondedDeviceExists() {
  String storedAddress = BLEBondMiddleware::getServerAddress();

  if (storedAddress.isEmpty()) {
    Serial.println("No server address stored in NVS.");
    return false;
  } else {
    Serial.println("Server address stored in NVS.");
    return true;
  }
}

bool BLEBondMiddleware::isCurrentlyBonded() {
  auto clientList = NimBLEDevice::getClientList();
  for (auto client : *clientList) {
    if (client->isConnected()) {
      return true;
    }
  }
  return false;
}

void BLEBondMiddleware::printBondInformation() {
  preferences.begin("Wheeebo_Server", true); // Open NVS in read-only mode
  String storedAddress = preferences.getString("serverAddress", "");
  preferences.end(); // Close NVS

  if (storedAddress.isEmpty()) {
    Serial.println("No server address stored in NVS.");
  } else {
    Serial.print("Server address stored in NVS: ");
    Serial.println(storedAddress);
  }
}