#include "remote/include/application/remoteStateMachine.h"
#include "remote/include/application/bluetoothApplication.h"
#include "remote/include/application/buttonApplication.h"
#include "remote/include/constants.h"
#include "remote/include/hardware/chipHardware.h"
#include "remote/include/hardware/ledHardware.h"
#include "remote/include/hardware/pinHardware.h"
#include "remote/include/hardware/powerHardware.h"
#include "remote/include/hardware/serialHardware.h"
#include "remote/include/hardware/vibrationHardware.h"
#include "remote/include/hardware/wakeupHardware.h"
#include "remote/include/middleware/ble/bleBondMiddleware.h"
#include "remote/include/middleware/ble/bleConnectionMiddleware.h"
#include "remote/include/middleware/devmode/wifiDevModeMiddleware.h"
#include "remote/include/middleware/joystick/joystickSetupMiddleware.h"

#include "esp_sleep.h"
#include "esp_system.h"

// Watchdog timer owned by remote.cpp; fed during the dev-mode gesture's
// busy-poll loop (see pollDevModeGestureWhileHeld()).
extern hw_timer_t *timer;

#define PAIRING_BUTTON GPIO_NUM_36
#define LONG_PRESS_DURATION                                                    \
  2000 // 3000 milliseconds = 3 seconds for a long press
#define DEBUG_MODE true
RTC_DATA_ATTR bool debugModeFlag = false;
RTC_DATA_ATTR int rebootCount = 0;
#define REBOOT_MAX 3

unsigned long loop50Milliseconds = 0, loop1000Milliseconds = 0,
              loop100Milliseconds = 0;

int8_t RemoteStateMachine::batterySOC = 101;

unsigned char dyingBatteryAnimationCount = 0;

DroneDebugData RemoteStateMachine::droneDebugData;

NimBLEAdvertisedDevice RemoteStateMachine::scanResult;
NimBLEAddress RemoteStateMachine::connectedServerAddress;
uint16_t RemoteStateMachine::connectedServerConnectionID;

// Initialize the static member variable
RemoteState RemoteStateMachine::currentState = RemoteState::INITIALIZING;
bool RemoteStateMachine::stateEntryActionsPerformed = false;

// Wi-Fi Remote Test Mode entry gesture state (matches production wheeebo's
// WiFi-OTA gesture: hold pairing button + tap joystick push button 10x).
uint8_t RemoteStateMachine::devTapCount = 0;
int RemoteStateMachine::devLastStickP = HIGH;
unsigned long RemoteStateMachine::devLastTapMs = 0;

void RemoteStateMachine::initialize() {
  // Initialize the state machine

  SerialHardware::initializeSerialConnection();
  BluetoothApplication::initializeBLEDevice();
  PinHardware::initializePins();

  ChipHardware::printChipInformation();

  JoystickSetupMiddleware::initializeJoystick();

  bool isCharging = handlePlugInEvent();

  PowerHardware::setBatterySOC();

  if (!isCharging) {
    Serial.println("Not charging");

    checkRemoteBattery();

    LEDHardware::InitializingAnimation();
    VibrationHardware::InitializingVibration();

    WakeupHardware::checkWakeupCause([]() {
      if (BLEBondMiddleware::checkIfBondedDeviceExists()) {
        RemoteStateMachine::handleEvent(RemoteEvent::RECONNECTING);
      } else {
        RemoteStateMachine::handleEvent(RemoteEvent::START_SCANNING);
      }
    });
  }
}

unsigned long buttonPressTime = 0;
bool isLongPress = false;

void RemoteStateMachine::checkButtonPress() {
  if (digitalRead(PAIRING_BUTTON) == LOW) { // Check if button is pressed
    if (buttonPressTime == 0) { // Record the time when button is first pressed
      buttonPressTime = millis();
    }
    // else if (millis() - buttonPressTime > LONG_PRESS_DURATION) {
    //   if (!isLongPress) {
    //     isLongPress = true;
    //     RemoteStateMachine::handleLongPress();
    //   }
    // }
  } else if (buttonPressTime != 0) {
    if (!isLongPress) {
      RemoteStateMachine::handleShortPress();
    }
    // Reset press variables
    buttonPressTime = 0;
    isLongPress = false;
  }
}

// Wi-Fi Remote Test Mode entry gesture: hold the pairing button and tap the
// joystick push button (STICK_P) 10 times, while SCANNING (not yet paired,
// not charging) -- identical UX to production wheeebo's WiFi-OTA gesture, so
// there is only one gesture to remember across every Wheeebo firmware.
void RemoteStateMachine::checkDevModeGesture() {
  if (currentState != RemoteState::SCANNING) {
    devTapCount = 0;
    devLastStickP = HIGH;
    return;
  }

  // The pairing button must be held down throughout the whole gesture.
  if (digitalRead(PAIRING_BUTTON) != LOW) {
    devTapCount = 0;
    devLastStickP = HIGH;
    return;
  }

  unsigned long now = millis();

  // Drop a stale partial gesture if taps come too slowly.
  if (devTapCount > 0 && (now - devLastTapMs) > 3000) {
    devTapCount = 0;
  }

  // Count press edges of the joystick push button (pressed = LOW), debounced.
  int stickP = digitalRead(STICK_P);
  if (devLastStickP == HIGH && stickP == LOW && (now - devLastTapMs) > 60) {
    devTapCount++;
    devLastTapMs = now;
    Serial.printf("Dev-mode gesture: joystick tap %d/10\n", devTapCount);

    if (devTapCount >= 10) {
      devTapCount = 0;
      isLongPress = true; // suppress checkButtonPress() short-press on release
      Serial.println("Dev-mode gesture complete -> entering Wi-Fi Remote Test Mode");
      WifiDevModeMiddleware::startDevMode(); // never returns
    }
  }
  devLastStickP = stickP;
}

// While the pairing button is held during SCANNING, the BLE scan would block
// button sampling and the 10-tap gesture would be missed. So whenever the
// pairing button is held we pause here and poll the taps in a tight loop
// until the gesture completes (-> dev mode, never returns) or the button is
// released. Mirrors production wheeebo's pollOtaGestureWhileHeld() exactly.
void RemoteStateMachine::pollDevModeGestureWhileHeld() {
  if (currentState != RemoteState::SCANNING) {
    return;
  }
  if (digitalRead(PAIRING_BUTTON) != LOW) {
    return; // not held -> normal scanning, no overhead
  }
  Serial.println("Dev-mode gesture: pairing held, polling joystick taps...");
  while (digitalRead(PAIRING_BUTTON) == LOW) {
    if (timer != nullptr) {
      timerWrite(timer, 0); // feed watchdog during the busy-poll
    }
    checkDevModeGesture(); // counts taps; enters dev mode at 10 (never returns)
    delay(5);               // ~5ms sampling, well under the 60ms tap debounce
  }
  // Button released before completing -> drop the partial gesture.
  devTapCount = 0;
  devLastStickP = HIGH;
}

void RemoteStateMachine::handleLongPress() {
  Serial.println("Long press detected. Deleting server address.");
  BluetoothApplication::deleteServerAddress(); // Function to delete the stored
                                               // server address

  handleEvent(RemoteEvent::SLEEP);
}

void RemoteStateMachine::handleShortPress() {
  Serial.println("Short press detected. Starting connection process.");

  if (RemoteStateMachine::getCurrentState() != RemoteState::BONDED) {
    if (BLEBondMiddleware::checkIfBondedDeviceExists()) {
      handleEvent(RemoteEvent::RECONNECTING);
    } else {
      handleEvent(RemoteEvent::START_SCANNING);
    }
  } else {
    Serial.println("Already bonded. No action taken.");
  }
}

void RemoteStateMachine::handleEvent(RemoteEvent event) {
  switch (event) {
  case SLEEP:
    Serial.println("...SLEEPING...");
    updateState(RemoteState::INITIALIZING);
    VibrationHardware::DisconnectedVibration();
    LEDHardware::DisconnectedAnimation(); // RED LED
    PowerHardware::enterDeepSleep();
    break;

  case REBOOT:
    Serial.println("...REBOOTING...");
    updateState(RemoteState::INITIALIZING);
    if(canReboot()) {
      performedReboot();
      esp_sleep_enable_timer_wakeup(1 * 1000000); // 1秒後にwakeup
    } else{
      resetRebootCount();
      Serial.println("...SLEEPING...");
      VibrationHardware::DisconnectedVibration();
      LEDHardware::DisconnectedAnimation(); // RED LED
    }
    PowerHardware::enterDeepSleep();
    break;
  case PLUGGED_IN:
    Serial.println("...PLUGGED IN...");
    VibrationHardware::ChargingVibration();

    BluetoothApplication::deleteServerAddress();
    BluetoothApplication::disconnectServer();
    updateState(RemoteState::CHARGING);
    break;
  case START_SCANNING:
    Serial.println("...SCANNING...");
    updateState(RemoteState::SCANNING);
    LEDHardware::ScanningAnimation();
    BluetoothApplication::scanForServer(); // Function to start
                                           // connection process

    break;
  case RECONNECTING:
    Serial.println("...RECONNECTING...");
    updateState(RemoteState::CONNECTING);

    BluetoothApplication::reconnectToServer(); // Function to reconnect
                                               // to server

    break;
  case SERVER_FOUND:
    Serial.println("...SERVER FOUND...");
    updateState(RemoteState::CONNECTING);

    BluetoothApplication::connectToServer(); // Function to connect to server

    break;
  case DEVICE_CONNECTED:
    Serial.println("...CONNECTED...");
    updateState(RemoteState::CONNECTED);
    resetRebootCount_wasConnected(); //過去接続成功した後のリトライは+1回

    LEDHardware::ConnectedAnimation(); // Function to animate the LED when

    BluetoothApplication::retrieveService(); // Function to retrieve the service
    break;
  case SERVICE_FOUND:
    Serial.println("...SERVICE FOUND...");
    BluetoothApplication::retrieveErrorCharacteristic();
    break;
  case SERVICE_REFUSED:
    Serial.println("...SERVICE REFUSED...");
    BluetoothApplication::disconnectServer(); // Function to disconnect the
    RemoteStateMachine::handleEvent(RemoteEvent::REBOOT);
    // server
    break;
  case PAIRING_CHARACTERISTIC_FOUND:
    Serial.println("...PAIRING CHARACTERISTIC FOUND...");

    // We start subscribing to the pairing characteristic here
    BluetoothApplication::subscribePairingCharacteristicToNotifications();

    BluetoothApplication::sendNVSFlagToClient(
        BluetoothApplication::getServerAddress().isEmpty());

    BluetoothApplication::retrieveCharacteristic(); // Function to retrieve the
                                                    // message characteristic
    break;
  case PAIRING_CHARACTERISTIC_REFUSED:
    Serial.println("...PAIRING CHARACTERISTIC REFUSED...");
    BluetoothApplication::disconnectServer(); // Function to disconnect the
                                              // server
    RemoteStateMachine::handleEvent(RemoteEvent::REBOOT);

    break;
  case MSG_CHARACTERISTIC_FOUND:
    Serial.println("...CHARACTERISTIC FOUND...");
    // We dont directly start subscribing here because we want to have the
    // option for a trigger available.
    handleEvent(RemoteEvent::DEVICE_BONDED);

    break;
  case MSG_CHARACTERISTIC_REFUSED:
    Serial.println("...CHARACTERISTIC REFUSED...");
    BluetoothApplication::disconnectServer(); // Function to disconnect the
                                              // server
    RemoteStateMachine::handleEvent(RemoteEvent::REBOOT);

    break;

  case DEVICE_BONDED:
    Serial.println("...BONDED...");

    updateState(RemoteState::BONDED);
    VibrationHardware::BondedAnimation();

    // We start subscribing to the message characteristic here
    BluetoothApplication::subscribeMessageCharacteristicToNotifications();

    break;
  case DEVICE_REJECTED:
    Serial.println("...REJECTING CONNECTION...");

    BluetoothApplication::deleteServerAddress(); // Function to delete the
                                                 // stored server address

    BluetoothApplication::disconnectServer(); // Function to disconnect the
    // server
    RemoteStateMachine::handleEvent(RemoteEvent::SLEEP);

    break;
  }
}

void RemoteStateMachine::manageStateActions() {
  switch (currentState) {
  case RemoteState::INITIALIZING:
    break;
  case RemoteState::CHARGING:
    // 100msec cycle task
    if (loop100Milliseconds < millis()) {

      if (!digitalRead(STAT1) == LOW) {
        PowerHardware::enterDeepSleep();
      }

      LEDHardware::ChargingAnimation(batterySOC);

      RemoteStateMachine::updateDebugModeFlag();

      Serial.print("Charging Mode: ");
      Serial.println(String(batterySOC) + "%" + ", " +
                     String(analogRead(V_BAT)));

      loop100Milliseconds = millis() + 100;
    }
    break;
  case RemoteState::SCANNING:
    // リモコンテストモードのジェスチャー: ペアリングボタン押しっぱなし +
    // ジョイスティック押し込み10連打。タップの立ち上がりを取りこぼさないよう
    // 毎ループ確認する。
    checkDevModeGesture();
    if (loop1000Milliseconds < millis()) {
      handlePlugInEvent();
      loop1000Milliseconds = millis() + 1000;
    }
    break;
  case RemoteState::CONNECTING:
    if (loop1000Milliseconds < millis()) {
      handlePlugInEvent();
      loop1000Milliseconds = millis() + 1000;
    }
    // Actions for Connected state
    break;
  case RemoteState::CONNECTED:
    if (loop1000Milliseconds < millis()) {
      handlePlugInEvent();
      loop1000Milliseconds = millis() + 1000;
    }
    // Actions for Connected state
    break;
  case RemoteState::BONDED:

    // 50msec cycle task
    if (loop50Milliseconds < millis()) {
      BluetoothApplication::sendDataToServer();
      loop50Milliseconds = millis() + 50;
    }

    if (loop1000Milliseconds < millis()) {
      handlePlugInEvent();

      LEDHardware::BondedAnimation(droneDebugData.Battery_SOC);
      // Play dyingBattery vibrate animation on remote if droneDebugData.Battery_SOC <= 20
      if((dyingBatteryAnimationCount++ % 2 == 0) && droneDebugData.Battery_SOC <= 20) {
          VibrationHardware::ChargingVibration();
      }

      int rssi = BluetoothApplication::getRssi();

      Serial.println(
          "Mtr1: " + String(droneDebugData.mt1_val) +
          " Mtr2: " + String(droneDebugData.mt2_val) +
          " R_MS: " + String(byteToFloat(droneDebugData.motorSpeed8bit_R, 0.0, 1000.0)) + "Hz " +
          "L_MS: " + String(byteToFloat(droneDebugData.motorSpeed8bit_L, 0.0, 1000.0)) + "Hz " +
          "INA_1: " + String(byteToFloat(droneDebugData.current_INA_1_byte, -50.0, 50.0)) + "A " +
          "INA_2: " + String(byteToFloat(droneDebugData.current_INA_2_byte, -50.0, 50.0)) + "A " +
          "Temp: " + String(byteToFloat(droneDebugData.thermistor_value_byte, -20.0, 100.0)) + "C " +
          "BattCrnt: " + String(byteToFloat(droneDebugData.Battery_Current_byte, 0.0, 27500.0) * 2 / 1000) + "A " +
          "drone_SOC: " + String(droneDebugData.Battery_SOC) + "% " +
          "remote_SOC: " + String(batterySOC) + "% " +
          "rssi: " + String(rssi));
      loop1000Milliseconds = millis() + 1000;
    }

    break;
  case RemoteState::REJECTING_CONNECTION:

    // 1000msec cycle task
    if (loop1000Milliseconds < millis()) {
      handlePlugInEvent();
      loop1000Milliseconds = millis() + 1000;
    }
    break;
  case RemoteState::DISCONNECTING:

    // 1000msec cycle task
    if (loop1000Milliseconds < millis()) {
      handlePlugInEvent();
      loop1000Milliseconds = millis() + 1000;
    }
    break;
  }
}

float RemoteStateMachine::byteToFloat(byte value, float minValue,
                                      float maxValue) {
  return minValue + (maxValue - minValue) * ((float)value / 255.0);
}

void RemoteStateMachine::checkRemoteBattery() {
  if (batterySOC < BAT_LED2_PERCENT && batterySOC >= BAT_LED1_PERCENT) {
    LEDHardware::LowRemoteBatteryAnimation(batterySOC);
  } else if (batterySOC < BATT_LOW) {
    Serial.println("battery critical, shutting down... " + String(batterySOC) + "%" + ", " + String(analogRead(V_BAT)));
    VibrationHardware::DyingAnimation();
    handleEvent(RemoteEvent::SLEEP);
  }
}

bool RemoteStateMachine::handlePlugInEvent() {
  RemoteStateMachine::updateDebugModeFlag();

  if (!debugModeFlag) {
    if (digitalRead(STAT1) == LOW) { // Charging

      handleEvent(RemoteEvent::PLUGGED_IN);
      return true;
    }
  }
  return false;
}

void RemoteStateMachine::updateState(RemoteState newState) {
  currentState = newState;
  stateEntryActionsPerformed =
      false; // Assuming you have this flag to handle state entry actions
}

RemoteState RemoteStateMachine::getCurrentState() { return currentState; }

NimBLEAdvertisedDevice RemoteStateMachine::getScanResult() {
  return scanResult;
}

void RemoteStateMachine::setScanResult(NimBLEAdvertisedDevice &result) {
  scanResult = result;
}

void RemoteStateMachine::setConnectedServerAddress(
    const NimBLEAddress &address) {
  connectedServerAddress = address;
}

void RemoteStateMachine::setConnectedServerConnectionID(
    uint16_t &connectionID) {
  connectedServerConnectionID = connectionID;
}

void RemoteStateMachine::setDroneDebugData(DroneDebugData data) {
  droneDebugData = data;
}

DroneDebugData RemoteStateMachine::getDebugData() { return droneDebugData; }

void RemoteStateMachine::setBatterySOC(int8_t battery) { batterySOC = battery; }
int8_t RemoteStateMachine::getRemoteBatterySOC() {return batterySOC;}

void RemoteStateMachine::updateDebugModeFlag() {
  if (DEBUG_MODE && Serial.available() > 0) {
    char input = Serial.read();
    switch (input) {
      case '0':
        debugModeFlag = true;
        Serial.println("Switched to DebugMode ON");
        break;
      case '1':
        debugModeFlag = false;
        Serial.println("Switched to DebugMode OFF");
        break;
      case '5':
        Serial.println("Forcing sleep ***************************");
        Serial.flush();
        handleEvent(RemoteEvent::SLEEP);
      default:
        Serial.println("Undefined input detected: ");
        break;
    }
  }
}

void RemoteStateMachine::resetRebootCount() {
  rebootCount = 1;
}
void RemoteStateMachine::resetRebootCount_wasConnected() {
  rebootCount = 0;
}
void RemoteStateMachine::performedReboot() {
  rebootCount++;
}
bool RemoteStateMachine::canReboot() {
  return rebootCount < REBOOT_MAX;
}
