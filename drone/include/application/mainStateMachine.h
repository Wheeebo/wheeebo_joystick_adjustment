// AppStateMachine.h
#ifndef MAIN_STATE_MACHINE_H
#define MAIN_STATE_MACHINE_H

#include "drone/include/middleware/ble/bleSetupMiddleware.h"
#include <NimBLEDevice.h>

enum DroneState {
  INITIALIZING,
  IDLE,
  ADVERTISING,
  PAIRING,
  CONNECTED,
  REJECTING_CONNECTION,
  BONDED,
  SENDING_MESSAGES,
  DISCONNECTING
};

enum DroneEvent {
  IDLING,
  START_ADVERTISING,
  STOP_ADVERTISING,
  DEVICE_BONDED,
  DEVICE_CONNECTED,
  DEVICE_REJECTED,
  DEVICE_DISCONNECTED,
  MESSAGE_SENT,
  // Add other events as needed
};

class MainStateMachine {
public:
  static void checkButtonPress();
  static void manageStateActions();
  static void handleEvent(DroneEvent event);
  static DroneState getCurrentState();
  static void initialize();

  static void updateState(DroneState newState);
  static void setConnectedClientAddress(const NimBLEAddress &address);
  static void setConnectedClientConnectionID(uint16_t &connectionID);
  static void setClientHasStoredBondInformation(int hasBondInformation);
  static void setRemoteData(RemoteData remoteData);
  static RemoteData getRemoteData();
  static void setBatterySOC(uint16_t soc);
  static uint16_t getBatterySOC();
  static void setMT1Val(uint8_t val);
  static uint8_t getMT1Val();
  static void setMT2Val(uint8_t val);
  static uint8_t getMT2Val();
  static void setXVal(int val);
  static int getXVal();
  static void setYVal(int val);
  static int getYVal();
  static byte getMotorSpeed8bit_R();
  static void setMotorSpeed8bit_R(byte val);
  static byte getMotorSpeed8bit_L();
  static void setMotorSpeed8bit_L(byte val);
  static byte getCurrent_INA_1_byte();
  static void setCurrent_INA_1_byte(byte val);
  static byte getCurrent_INA_2_byte();
  static void setCurrent_INA_2_byte(byte val);
  static byte getThermistor_value_byte();
  static void setThermistor_value_byte(byte val);
  static byte getBattery_Current_byte();
  static void setBattery_Current_byte(byte val);
  static void checkDroneBattery();

private:
  static DroneState currentState;
  static void handleLongPress();
  static void handleShortPress();
  static void checkAddressMatch();
  static bool stateEntryActionsPerformed;
  static RemoteData remoteData;
  static NimBLEAddress connectedClientAddress;
  static uint16_t connectedClientConnectionID;
  static int clientHasStoredBondInformation;
  const static int noStoredBondInformation = 1;
  const static int storedBondInformationMatches = 2;
  const static int storedBondInformationDoesNotMatch = 3;
  static int x_val, y_val;
  static uint8_t mt1_val, mt2_val;
  static uint16_t Battery_SOC;
  static byte motorSpeed8bit_R, motorSpeed8bit_L;
  static byte current_INA_1_byte, current_INA_2_byte, thermistor_value_byte;
  static byte Battery_Current_byte;
};

#endif // MAIN_STATE_MACHINE_H
