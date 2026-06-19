// AppStateMachine.cpp
#include "drone/include/application/mainStateMachine.h"
#include "constants/ble/pairingCodes.h"
#include "drone/include/application/bluetoothApplication.h"
#include "drone/include/application/buttonApplication.h"
#include "drone/include/constants.h"
#include "drone/include/constants/ble/ble_connection_flags.h"
#include "drone/include/hardware/chipHardware.h"
#include "drone/include/hardware/i2cHardware.h"
#include "drone/include/hardware/motor_hardware.h"
#include "drone/include/hardware/pinManagement.h"
#include "drone/include/middleware/ble/bleBondMiddleware.h"
#include "drone/include/middleware/ble/bleConnectionMiddleware.h"
#include "drone/include/middleware/joystick_mapping.h"

#define PAIRING_BUTTON GPIO_NUM_27
#define LONG_PRESS_DURATION                                                    \
  2000 // 3000 milliseconds = 3 seconds for a long press
#define CLIENT_HAS_STORED_BOND_INFORMATION_INIT -1
#define CLIENT_HAS_STORED_BOND_INFORMATION 0
#define CLIENT_DOESNT_HAVE_STORED_BOND_INFORMATION 1

unsigned long loop50Milliseconds = 0, loop1000Milliseconds = 0;

RemoteData MainStateMachine::remoteData = {128, 128, 0};

NimBLEAddress MainStateMachine::connectedClientAddress;
uint16_t MainStateMachine::connectedClientConnectionID;
int MainStateMachine::clientHasStoredBondInformation =
    CLIENT_HAS_STORED_BOND_INFORMATION_INIT;

// Initialize the static member variable
DroneState MainStateMachine::currentState = DroneState::INITIALIZING;
bool MainStateMachine::stateEntryActionsPerformed = false;

// Initialize debugging static member variables
int MainStateMachine::x_val;
int MainStateMachine::y_val;
uint8_t MainStateMachine::mt1_val;
uint8_t MainStateMachine::mt2_val;
uint16_t MainStateMachine::Battery_SOC;
byte MainStateMachine::motorSpeed8bit_R;
byte MainStateMachine::motorSpeed8bit_L;
byte MainStateMachine::current_INA_1_byte;
byte MainStateMachine::current_INA_2_byte;
byte MainStateMachine::thermistor_value_byte;
byte MainStateMachine::Battery_Current_byte;

////// Joystick mapping variables //////

// ブレーキタイマー関連の変数
static unsigned long brakeStartTime = 0;

// ブレーキ持続時間（ミリ秒）
// 300ms以上のブレーキを適用することを推奨
const unsigned long brakeDuration = 350;
bool brakeApplied = false;

// モータの方向状態を追跡する変数
bool lastDirR = LOW;
bool lastDirL = LOW;

int motorRight, motorLeft;
int motorRightRaw, motorLeftRaw;
int motorRightPrevious = 0;
int motorLeftPrevious = 0;

void resetMotorValues() {
  motorRight = 0;
  motorLeft = 0;
}

void resetRightMotorValue() { motorRight = 0; }

void resetLeftMotorValue() { motorLeft = 0; }

// ADVERTISING state variables
// unsigned long MainStateMachine::advertisingStartTime = 0;
// bool MainStateMachine::advertisingTimeoutChecked = false;

void MainStateMachine::initialize() {
  // Initialize the state machine

  Serial.begin(115200);

  while (!Serial) {
    // wait for seria port to connect. Needed for native USB port only
    if (millis() > 500) // TODO investigate why this value was set to 5000ms
      break;
  }
  delay(100);

  PinManagement::initializePins(); // Initialize the pins

  ChipHardware::initializeChip(); // Initialize the chip

  I2CHardware::initializeI2C(); // Initialize the I2C bus

  MotorHardware::initializeMotors(); // Initialize the motors

  BluetoothApplication::initializeBLEServer(); // Initialize the BLE server,
                                               // create the service and
                                               // characteristics

  handleEvent(DroneEvent::IDLING);
  MainStateMachine::handleEvent(DroneEvent::START_ADVERTISING);
}

unsigned long buttonPressTime = 0;
bool isLongPress = false;

void MainStateMachine::checkButtonPress() {

  if (digitalRead(PAIRING_BUTTON) == LOW) { // Check if button is pressed
    if (buttonPressTime == 0) { // Record the time when button is first pressed
      buttonPressTime = millis();
    }
    // else if (millis() - buttonPressTime > LONG_PRESS_DURATION) {
    //   if (!isLongPress) {
    //     isLongPress = true;
    //     MainStateMachine::handleLongPress();
    //   }
    // }
  } else if (buttonPressTime != 0) {
    if (!isLongPress) {
      MainStateMachine::handleShortPress();
    }
    // Reset press variables
    buttonPressTime = 0;
    isLongPress = false;
  }
}

void MainStateMachine::handleLongPress() {
  while (digitalRead(PAIRING_BUTTON) == LOW) {

    // 1000msec cycle task
    if (loop1000Milliseconds < millis()) {

      Serial.println(
          "mt1_val: " + String(mt1_val) + ", mt2_val: " + String(mt2_val) +
          ", motorSpeed8bit_R: " + String(motorSpeed8bit_R) +
          ", motorSpeed8bit_L: " + String(motorSpeed8bit_L) +
          ", current_INA_1_byte: " + String(current_INA_1_byte) +
          ", current_INA_2_byte: " + String(current_INA_2_byte) +
          ", thermistor_value_byte: " + String(thermistor_value_byte) +
          ", Battery_Current_byte: " + String(Battery_Current_byte) +
          ", Battery_SOC: " + String(Battery_SOC));
      loop1000Milliseconds = millis() + 1000;
    }
  }
}

void MainStateMachine::handleShortPress() {

  if (currentState == DroneState::ADVERTISING) {

    Serial.println("Short press detected. Exiting Pairing Mode.");

    if (BLEBondMiddleware::getClientAddress().isEmpty()) {

      BLEConnectionMiddleware::stopAdvertising(); // Function to stop
                                                  // advertising the BLE device
      MainStateMachine::handleEvent(DroneEvent::STOP_ADVERTISING);
    } else {
      BLEBondMiddleware::deleteClientAddress(); // Function to delete the stored
      // client address
      MainStateMachine::handleEvent(DroneEvent::START_ADVERTISING);
    }

  } else {

    Serial.println("Short press detected. Entering Pairing Mode.");

    if (!BLEBondMiddleware::getClientAddress().isEmpty()) {
      BluetoothApplication::sendPairingMessageToClient(
          PairingCodes::disconnectCurrentlyPairedBond);

      BluetoothApplication::disconnectClient(); // Function to disconnect the
                                                // client
      BLEBondMiddleware::deleteClientAddress(); // Function to delete the stored
                                                // client address
    }
    MainStateMachine::handleEvent(DroneEvent::START_ADVERTISING);
  }
}

void MainStateMachine::handleEvent(DroneEvent event) {
  switch (event) {
  case IDLING:
    updateState(DroneState::IDLE);
    break;
  case START_ADVERTISING:
    Serial.println("...ADVERTISING...");
    updateState(DroneState::ADVERTISING);

    BluetoothApplication::enterPairingMode(); // Start advertising the BLE
                                              // device
    break;
  case STOP_ADVERTISING:
    Serial.println("...IDLE...");
    updateState(DroneState::IDLE);

    break;
  case DEVICE_CONNECTED:
    Serial.println("...CONNECTED...");

    updateState(DroneState::CONNECTED);

    break;
  case DEVICE_BONDED:
    Serial.println("...BONDED...");

    // This event happens when the remote controller and drone agree to stay
    // bonded and connected.
    MotorHardware::deactivateBrakes();
    updateState(DroneState::BONDED);

    break;
  case DEVICE_REJECTED:
    Serial.println("...REJECTING CONNECTION...");
    updateState(DroneState::DISCONNECTING);

    break;
  case DEVICE_DISCONNECTED:
    Serial.println("...DISCONNECTED...");

    MotorHardware::activateBrakes();
    resetMotorValues();

    remoteData.stick_p = 0;
    remoteData.stick_x = 128;
    remoteData.stick_y = 128;
    updateState(DroneState::IDLE);
    handleEvent(DroneEvent::START_ADVERTISING);
    break;
  }
  // Optionally, call manageStateActions here or ensure it's called in your main
  // loop
}

void MainStateMachine::manageStateActions() {
  switch (currentState) {
  case DroneState::IDLE:
    break;
  case DroneState::ADVERTISING:
    break;
  case DroneState::CONNECTED:

    // 1000msec cycle task
    if (loop1000Milliseconds < millis()) {

      // check if the connected client address matches the stored address in NVS
      Serial.println("IN CONNECTED STATE");
      if (clientHasStoredBondInformation !=
          CLIENT_HAS_STORED_BOND_INFORMATION_INIT) {
        checkAddressMatch();
      }
      loop1000Milliseconds = millis() + 1000;
    }

    // Actions for Connected state
    break;
  case DroneState::BONDED:

    if (loop50Milliseconds < millis()) {

      uint16_t stickX = MainStateMachine::getRemoteData().stick_x;
      uint16_t stickY = MainStateMachine::getRemoteData().stick_y;
      Serial.println("stick_x=" + String(stickX) + ", stick_y=" + String(stickY));

      // Apply dynamic range scaling to handle hardware drift in remotes
      uint8_t scaledX = JoystickRangeScaler::scaleStickX(stickX);
      uint8_t scaledY = JoystickRangeScaler::scaleStickY(stickY);

      std::pair<int, int> motorPair =
          JoystickMapping::joystickToMotorConversion(
              scaledX, scaledY, motorRightPrevious, motorLeftPrevious);

      motorRight = motorPair.first;
      motorLeft = motorPair.second;

      int motorRightChange = motorRight * motorRightPrevious;
      int motorLeftChange = motorLeft * motorLeftPrevious;

      // モータ値が急変したか、または両方のモータの方向が変わったかどうかを判断
      int x_change_rate = abs(motorRight - motorRightPrevious);
      int y_change_rate = abs(motorLeft - motorLeftPrevious);
      const int threshold = 40; // 変化率の閾値

      // 前回値更新
      motorRightPrevious = motorRight;
      motorLeftPrevious = motorLeft;

      // モータの方向が変わるかどうかを判断
      bool newDirR = motorRight >= 0 ? HIGH : LOW;
      bool newDirL = motorLeft >= 0 ? HIGH : LOW;

      if (x_change_rate > threshold || y_change_rate > threshold ||
          motorLeftChange < 0 || motorRightChange < 0) {
        brakeApplied = true;
        brakeStartTime = millis();
        MotorHardware::activateBrakes();
        Serial.println("Braking");
      }

      // ブレーキがかかっていて、XXXms経過したかチェック
      if (brakeApplied && millis() - brakeStartTime >= brakeDuration) {
        brakeApplied = false;
        MotorHardware::deactivateBrakes();
      }

      checkDroneBattery();

      // for nG4 servo of Foward/Reverse Mode
      // Conversion from Calcurated Value to Servo PWM
      mt1_val = map(motorRight, -127, 127, 0, 180); // 右
      mt2_val = map(motorLeft, -127, 127, 0, 180);

      MotorHardware::setMotorSpeed(mt1_val, mt2_val);

      MainStateMachine::setMT1Val(mt1_val);
      MainStateMachine::setMT2Val(mt2_val);

      loop50Milliseconds = millis() + 50;
    }

    // 1000msec cycle task
    if (loop1000Milliseconds < millis()) {

      BluetoothApplication::sendMessageToClient(DroneDebugData(
          mt1_val, mt2_val, motorSpeed8bit_R, motorSpeed8bit_L,
          current_INA_1_byte, current_INA_2_byte, thermistor_value_byte,
          Battery_SOC, Battery_Current_byte));

      loop1000Milliseconds = millis() + 1000;
    }
    break;
  case DroneState::DISCONNECTING:

    // 50msec cycle task
    if (loop50Milliseconds < millis()) {
      BluetoothApplication::sendPairingMessageToClient(
          PairingCodes::clientAddressMismatch);
      loop50Milliseconds = millis() + 50;
    }
    break;
  }
}

void MainStateMachine::updateState(DroneState newState) {
  currentState = newState;
  stateEntryActionsPerformed =
      false; // Assuming you have this flag to handle state entry actions
}

void MainStateMachine::checkDroneBattery() {
  // バッテリSOCが0以下の場合、両方のモータを停止
  if (MainStateMachine::getBatterySOC() <= 0) {
    MotorHardware::activateBrakes();
    resetMotorValues();
  }
}

void MainStateMachine::setRemoteData(RemoteData data) { remoteData = data; }

RemoteData MainStateMachine::getRemoteData() { return remoteData; }

DroneState MainStateMachine::getCurrentState() { return currentState; }

void MainStateMachine::setConnectedClientAddress(const NimBLEAddress &address) {
  connectedClientAddress = address;
}

void MainStateMachine::setConnectedClientConnectionID(uint16_t &connectionID) {
  connectedClientConnectionID = connectionID;
}

void MainStateMachine::setClientHasStoredBondInformation(
    int hasBondInformation) {
  clientHasStoredBondInformation = hasBondInformation;
}

void MainStateMachine::setBatterySOC(uint16_t soc) { Battery_SOC = soc; }

uint16_t MainStateMachine::getBatterySOC() { return Battery_SOC; }

void MainStateMachine::setMT1Val(uint8_t val) { mt1_val = val; }

uint8_t MainStateMachine::getMT1Val() { return mt1_val; }

void MainStateMachine::setMT2Val(uint8_t val) { mt2_val = val; }

uint8_t MainStateMachine::getMT2Val() { return mt2_val; }

void MainStateMachine::setXVal(int val) { x_val = val; }

int MainStateMachine::getXVal() { return x_val; }

void MainStateMachine::setYVal(int val) { y_val = val; }

int MainStateMachine::getYVal() { return y_val; }

byte MainStateMachine::getMotorSpeed8bit_R() { return motorSpeed8bit_R; }

void MainStateMachine::setMotorSpeed8bit_R(byte val) { motorSpeed8bit_R = val; }

byte MainStateMachine::getMotorSpeed8bit_L() { return motorSpeed8bit_L; }

void MainStateMachine::setMotorSpeed8bit_L(byte val) { motorSpeed8bit_L = val; }

byte MainStateMachine::getCurrent_INA_1_byte() { return current_INA_1_byte; }

void MainStateMachine::setCurrent_INA_1_byte(byte val) {
  current_INA_1_byte = val;
}

byte MainStateMachine::getCurrent_INA_2_byte() { return current_INA_2_byte; }

void MainStateMachine::setCurrent_INA_2_byte(byte val) {
  current_INA_2_byte = val;
}

byte MainStateMachine::getThermistor_value_byte() {
  return thermistor_value_byte;
}

void MainStateMachine::setThermistor_value_byte(byte val) {
  thermistor_value_byte = val;
}

byte MainStateMachine::getBattery_Current_byte() {
  return Battery_Current_byte;
}

void MainStateMachine::setBattery_Current_byte(byte val) {
  Battery_Current_byte = val;
}

void MainStateMachine::checkAddressMatch() {
  String storedAddress = BLEBondMiddleware::getClientAddress();
  NimBLEAddress storedNimbleAddress(storedAddress.c_str());

  // Return true if addresses match or if there's no stored address (meaning any
  // client can connect)
  if (storedAddress.isEmpty() &&
      clientHasStoredBondInformation == CLIENT_HAS_STORED_BOND_INFORMATION) {
    Serial.println("Client has stored bond information. Reject Device.");
    MainStateMachine::handleEvent(DroneEvent::DEVICE_REJECTED);
  } else if (storedAddress.isEmpty() &&
             clientHasStoredBondInformation ==
                 CLIENT_DOESNT_HAVE_STORED_BOND_INFORMATION) {
    Serial.println("No stored bond information. Accept Device.");
    MainStateMachine::handleEvent(DroneEvent::DEVICE_BONDED);
    BluetoothApplication::saveClientAddress(connectedClientAddress,
                                            connectedClientConnectionID);

  } else if (!storedAddress.isEmpty() &&
             connectedClientAddress == storedNimbleAddress) {
    Serial.println("Stored address matches connected address. Accept Device.");
    MainStateMachine::handleEvent(DroneEvent::DEVICE_BONDED);
  } else {
    Serial.println("Stored address does not match connected address. Reject "
                   "Device.");
    MainStateMachine::handleEvent(DroneEvent::DEVICE_REJECTED);
  }
}
