#include "drone/include/middleware/ble/bleBondMiddleware.h"
#include <Preferences.h>

Preferences preferences;

String BLEBondMiddleware::getClientAddress() {
  preferences.begin("Wheeebo_Server", true); // Open NVS in read-only mode
  String storedAddress = "";

  if (preferences.isKey("clientAddress")) {
    storedAddress = preferences.getString("clientAddress", "");
  } else {
    Serial.println("Client address not found in NVS.");
  }

  preferences.end(); // Close NVS

  return storedAddress;
}
uint16_t BLEBondMiddleware::getClientConnectionId() {
  preferences.begin("Wheeebo_Server", true); // Open NVS in read-only mode
  uint16_t storedConnId = 0;

  if (preferences.isKey("clientConnId")) {
    storedConnId = preferences.getUInt("clientConnId", 0);
    Serial.println("Client ID is " + String(storedConnId) + ".");
  } else {
    Serial.println("Client connection ID not found in NVS.");
  }

  preferences.end(); // Close NVS

  Serial.println("Client connection ID retrieved from NVS.");

  return storedConnId;
}
void BLEBondMiddleware::saveClientAddress(const NimBLEAddress &address,
                                          uint16_t connId) {
  preferences.begin("Wheeebo_Server", false); // Open NVS in read-write mode
  preferences.putString("clientAddress", address.toString().c_str());
  preferences.putUInt("clientConnId", connId);
  preferences.end(); // Close NVS
  Serial.println("Client address saved to NVS.");
}
void BLEBondMiddleware::deleteClientAddress() {
  preferences.begin("Wheeebo_Server", false); // Open NVS in read-write mode
  preferences.remove("clientAddress");
  preferences.remove("clientConnId");
  preferences.end(); // Close NVS
  Serial.println("Client address deleted from NVS.");
}

bool BLEBondMiddleware::checkIfBondedDeviceExists() {
  preferences.begin("Wheeebo_Server", true); // Open NVS in read-only mode
  String storedAddress = preferences.getString("clientAddress", "");
  preferences.end(); // Close NVS

  if (storedAddress.isEmpty()) {
    Serial.println("No client address exists in NVS.");
    return false;
  } else {
    Serial.println("Client address exists in NVS.");
    return true;
  }
}

void BLEBondMiddleware::printBondInformation() {
  preferences.begin("Wheeebo_Server", true); // Open NVS in read-only mode
  String storedAddress = preferences.getString("clientAddress", "");
  preferences.end(); // Close NVS

  if (storedAddress.isEmpty()) {
    Serial.println("No client address exists in NVS.");
  } else {
    Serial.print("Client address exists in NVS: ");
    Serial.println(storedAddress);
  }
}