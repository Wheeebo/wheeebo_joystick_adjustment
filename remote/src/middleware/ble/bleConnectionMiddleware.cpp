#include "remote/include/middleware/ble/bleConnectionMiddleware.h"
#include "remote/include/application/remoteStateMachine.h"
#include "remote/include/hardware/powerHardware.h"
#include "remote/include/middleware/ble/bleBondMiddleware.h"
#include "remote/include/middleware/ble/bleServiceMiddleware.h"
#include "remote/include/middleware/ble/bleSetupMiddleware.h"
#include "remote/include/hardware/vibrationHardware.h"

#include <vector>

#include <algorithm>

#define NOT_CONNECTED_RETRIES 3

NimBLEAdvertisedDevice
BLEConnectionMiddleware::scanForClosestServer(const char *serviceUUID) {
  for(int retry=0; retry<NOT_CONNECTED_RETRIES; retry++) {
    RemoteStateMachine::updateDebugModeFlag();
    Serial.println("Scanning for drones with specific service UUID...");
    VibrationHardware::InitializingRetryVibration();

    std::vector<NimBLEAdvertisedDevice> validDevices;

    int highestRSSI = INT_MIN;

    NimBLEScan *pBLEScan = NimBLEDevice::getScan();
    pBLEScan->setActiveScan(true);

    // スキャンを1秒ごとのスライスに分割する。各スライスの前でペアリングボタンの
    // 押下を確認し、押されていれば「リモコンテストモード」の10連打ジェスチャーを
    // ここでポーリングする（BLEスキャン中はボタン読み取りがブロックされるため、
    // SCANNING中にジェスチャーを検出できるのはこの場所だけ）。
    for (int slice = 0; slice < 3; slice++) {
      RemoteStateMachine::pollDevModeGestureWhileHeld();

      NimBLEScanResults devices = pBLEScan->start(1);

      for (int i = 0; i < devices.getCount(); i++) {
        NimBLEAdvertisedDevice device = devices.getDevice(i);
        if (device.isAdvertisingService(NimBLEUUID(serviceUUID))) {
          validDevices.push_back(device);
        }
      }

      if (!validDevices.empty()) {
        break;
      }
    }

    if (validDevices.empty()) {
      Serial.println("No devices found, commencing retry...2");
      continue;
    }

    // Sort the devices by RSSI in descending order
    std::sort(validDevices.begin(), validDevices.end(),
              [](NimBLEAdvertisedDevice &a, NimBLEAdvertisedDevice &b) {
                return a.getRSSI() > b.getRSSI();
              });

    if (validDevices[0].getRSSI() <= INT_MIN) {
      Serial.println("Devices out of range, commencing retry...");
      continue; //notConnected();
    }

    return validDevices[0];
  }
  Serial.println("No devices found.");
  notConnectedSleep();
  return NimBLEAdvertisedDevice();
}

bool BLEConnectionMiddleware::connectToServer(NimBLEClient *&client,
                                              const char *serviceUUID,
                                              const char *characteristicUUID) {

  NimBLEAdvertisedDevice server = RemoteStateMachine::getScanResult();

  Serial.print("Trying to connect to drone: ");
  Serial.println(server.toString().c_str());

  if (client->connect(&server)) {
    Serial.println("Successfully connected to a drone.");
    BLEBondMiddleware::saveServerAddress(
        server.getAddress()); // Save the device's address

    return true;
  } else {
    Serial.println("Failed to connect to the drone.");
  }

  return false;
}

void BLEConnectionMiddleware::notConnected() {
  RemoteStateMachine::handleEvent(RemoteEvent::REBOOT);
}

void BLEConnectionMiddleware::notConnectedSleep() {
  RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);
}

void BLEConnectionMiddleware::reconnectToServer(NimBLEClient *&pClient) {
  Serial.println("Reconnecting to the saved bonded device.");

  String serverAddress = BLEBondMiddleware::getServerAddress();
  if (serverAddress.isEmpty()) {
    Serial.println("No bonded device address saved.");

    BLEBondMiddleware::deleteServerAddress();

    // Start scanning if the server address is not accessible for some reason.
    RemoteStateMachine::handleEvent(RemoteEvent::START_SCANNING);
    return;
  }

  NimBLEAddress savedAddress(serverAddress.c_str());

  // Attempt to connect to the server
  Serial.print("Connecting to ");
  Serial.println(serverAddress.c_str());

  if (pClient->connect(savedAddress)) {
    Serial.println("Successfully reconnected to the server.");
    // onConnect callback is called here.
  } else {
    Serial.println("Failed to reconnect to the server.");

    NimBLEDevice::deleteClient(pClient);
    notConnected();
  }
  
}

void BLEConnectionMiddleware::scanForServer(const char *serviceUUID) {
  NimBLEAdvertisedDevice closestDevice = scanForClosestServer(serviceUUID);
  // TODO this should be able to handle 'closestDevice' is not found.
  // in that case, closestDevice.m_rssi would be -9999.
  Serial.println("Scan finished");

  RemoteStateMachine::setScanResult(closestDevice);
  RemoteStateMachine::handleEvent(RemoteEvent::SERVER_FOUND);
}
