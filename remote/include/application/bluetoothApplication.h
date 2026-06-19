#ifndef BLUETOOTH_APPLICATION_H
#define BLUETOOTH_APPLICATION_H

#include "remote/include/middleware/joystick/joystickSetupMiddleware.h"
#include <NimBLEDevice.h>
#include <vector>

struct DroneDebugData {
  uint8_t mt1_val;            ///< Value of mt1.
  uint8_t mt2_val;            ///< Value of mt2.
  byte motorSpeed8bit_R;      ///< Motor speed (8-bit) for the right motor.
  byte motorSpeed8bit_L;      ///< Motor speed (8-bit) for the left motor.
  byte current_INA_1_byte;    ///< Current value (byte) for INA 1.
  byte current_INA_2_byte;    ///< Current value (byte) for INA 2.
  byte thermistor_value_byte; ///< Value of the thermistor.
  uint16_t Battery_SOC;       ///< Battery state of charge.
  byte Battery_Current_byte;  ///< Current value (byte) of the battery.

  DroneDebugData() = default;

  /**
   * @brief Constructs a new BLETransmissionData object.
   *
   * @param mt1_val Value of mt1.
   * @param mt2_val Value of mt2.
   * @param motorSpeed8bit_R Motor speed (8-bit) for the right motor.
   * @param motorSpeed8bit_L Motor speed (8-bit) for the left motor.
   * @param current_INA_1_byte Current value (byte) for INA 1.
   * @param current_INA_2_byte Current value (byte) for INA 2.
   * @param thermistor_value_byte Value of the thermistor.
   * @param Battery_SOC Battery state of charge.
   * @param Battery_Current_byte Current value (byte) of the battery.
   */
  DroneDebugData(uint8_t mt1_val, uint8_t mt2_val, byte motorSpeed8bit_R,
                 byte motorSpeed8bit_L, byte current_INA_1_byte,
                 byte current_INA_2_byte, byte thermistor_value_byte,
                 uint16_t Battery_SOC, byte Battery_Current_byte)
      : mt1_val(mt1_val), mt2_val(mt2_val), motorSpeed8bit_R(motorSpeed8bit_R),
        motorSpeed8bit_L(motorSpeed8bit_L),
        current_INA_1_byte(current_INA_1_byte),
        current_INA_2_byte(current_INA_2_byte),
        thermistor_value_byte(thermistor_value_byte), Battery_SOC(Battery_SOC),
        Battery_Current_byte(Battery_Current_byte) {}
};

class BluetoothApplication {
public:
  static void initializeBLEDevice();
  static void deleteServerAddress();
  static String getServerAddress();
  static void reconnectToServer();
  static void scanForServer();
  static void connectToServer();
  static void retrieveService();
  static void retrieveErrorCharacteristic();
  static void retrieveCharacteristic();
  static void subscribeMessageCharacteristicToNotifications();
  static void subscribePairingCharacteristicToNotifications();
  static void sendNVSFlagToClient(const bool pairingCode);
  static void sendDataToServer();
  static void disconnectServer();
  static int  getRssi();

private:
  static void
  notifyMessageCallback(NimBLERemoteCharacteristic *pRemoteCharacteristic,
                        uint8_t *pData, size_t length, bool isNotify);
  static void notifyPairingMessageCallback(
      NimBLERemoteCharacteristic *pRemoteErrorCharacteristic, uint8_t *pData,
      size_t length, bool isNotify);
  static std::vector<uint8_t> serializeDataToServer(const RemoteData &data);
  static DroneDebugData deserialize(uint8_t *pData, size_t length);
};

#endif // BLUETOOTH_APPLICATION_H
