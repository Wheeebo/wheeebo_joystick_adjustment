#ifndef REMOTE_STATE_MACHINE_H
#define REMOTE_STATE_MACHINE_H

#include "remote/include/application/bluetoothApplication.h"
#include <NimBLEDevice.h>

enum RemoteState {
  INITIALIZING,
  SCANNING,
  CONNECTING,
  CONNECTED,
  REJECTING_CONNECTION,
  DISCONNECTING,
  DISCONNECTED,
  BONDED,
  CHARGING
};

enum RemoteEvent {
  SLEEP,
  PLUGGED_IN,
  START_SCANNING,
  RECONNECTING,
  SERVER_FOUND,
  SERVICE_FOUND,
  SERVICE_REFUSED,
  MSG_CHARACTERISTIC_FOUND,
  MSG_CHARACTERISTIC_REFUSED,
  PAIRING_CHARACTERISTIC_FOUND,
  PAIRING_CHARACTERISTIC_REFUSED,
  DEVICE_BONDED,
  DEVICE_CONNECTED,
  DEVICE_REJECTED,
  MESSAGE_SENT,
  REBOOT,
  // Add other events as needed
};

class RemoteStateMachine {
public:
  static void checkButtonPress();
  static void manageStateActions();
  static void handleEvent(RemoteEvent event);
  static RemoteState getCurrentState();
  static void initialize();

  static void updateState(RemoteState newState);
  static NimBLEAdvertisedDevice getScanResult();
  static void setScanResult(NimBLEAdvertisedDevice &result);
  static void setConnectedServerAddress(const NimBLEAddress &address);
  static void setConnectedServerConnectionID(uint16_t &connectionID);
  static void setDroneDebugData(DroneDebugData data);
  static DroneDebugData getDebugData();
  static void setBatterySOC(int8_t battery);
  static int8_t getRemoteBatterySOC();
  static void checkRemoteBattery();
  static void updateDebugModeFlag();

  static float byteToFloat(byte val, float min, float max);

private:
  static RemoteState currentState;
  static void handleLongPress();
  static void handleShortPress();
  static void checkAddressMatch();
  static bool stateEntryActionsPerformed;
  static NimBLEAdvertisedDevice scanResult;
  static NimBLEAddress connectedServerAddress;
  static uint16_t connectedServerConnectionID;
  const static int noStoredBondInformation = 1;
  const static int storedBondInformationMatches = 2;
  const static int storedBondInformationDoesNotMatch = 3;
  static DroneDebugData droneDebugData;
  static int8_t batterySOC;
  static bool handlePlugInEvent();

  static void resetRebootCount();
  static void resetRebootCount_wasConnected();
  static void performedReboot();
  static bool canReboot();
};

#endif // MAIN_STATE_MACHINE_H
