#ifndef BLUETOOTH_APPLICATION_H
#define BLUETOOTH_APPLICATION_H

#include <NimBLEDevice.h>

/**
 * @brief Represents BLE Tx data from the main Wheeebo.
 *
 * This class encapsulates the data transmitted from the BLE device on the main
 * board.
 */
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
  static void initializeBLEServer();
  static void enterPairingMode();
  static void saveClientAddress(const NimBLEAddress &address, uint16_t connId);
  static void sendRefreshBondedDeviceMessageToClient();
  static void disconnectClient();
  static void sendMessageToClient(const DroneDebugData message);
  static void sendPairingMessageToClient(const int pairingCode);

private:
  static std::vector<uint8_t> serializeDataToServer(const DroneDebugData &data);
};

#endif // BLUETOOTH_APPLICATION_H