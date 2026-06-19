#ifndef BLE_PROCESSING_H
#define BLE_PROCESSING_H

#include <Arduino.h>

/**
 * @brief Represents BLE Tx data from the main Wheeebo.
 *
 * This class encapsulates the data transmitted from the BLE device on the main
 * board.
 */
struct BLETransmissionData {
  uint8_t header = 0x01;
  uint8_t &mt1_val;            ///< Value of mt1.
  uint8_t &mt2_val;            ///< Value of mt2.
  byte &motorSpeed8bit_R;      ///< Motor speed (8-bit) for the right motor.
  byte &motorSpeed8bit_L;      ///< Motor speed (8-bit) for the left motor.
  byte &current_INA_1_byte;    ///< Current value (byte) for INA 1.
  byte &current_INA_2_byte;    ///< Current value (byte) for INA 2.
  byte &thermistor_value_byte; ///< Value of the thermistor.
  uint16_t &Battery_SOC;       ///< Battery state of charge.
  byte &Battery_Current_byte;  ///< Current value (byte) of the battery.
  uint8_t footer = 0x0d;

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
  BLETransmissionData(uint8_t &mt1_val, uint8_t &mt2_val,
                      byte &motorSpeed8bit_R, byte &motorSpeed8bit_L,
                      byte &current_INA_1_byte, byte &current_INA_2_byte,
                      byte &thermistor_value_byte, uint16_t &Battery_SOC,
                      byte &Battery_Current_byte)
      : mt1_val(mt1_val), mt2_val(mt2_val), motorSpeed8bit_R(motorSpeed8bit_R),
        motorSpeed8bit_L(motorSpeed8bit_L),
        current_INA_1_byte(current_INA_1_byte),
        current_INA_2_byte(current_INA_2_byte),
        thermistor_value_byte(thermistor_value_byte), Battery_SOC(Battery_SOC),
        Battery_Current_byte(Battery_Current_byte) {}
};

/**
 * @class BLEReceivingData
 * @brief Represents the data received from the remote controller via BLE.
 */
struct BLEReceivingData {
  uint8_t header = 0x01;
  bool &rx_flag;         /**< Flag indicating if data is being received. */
  uint8_t &rm_index;     /**< Index of the received data. */
  uint8_t (&rm_data)[6]; /**< Array to store the received data. */
  volatile uint8_t
      &stick_x; /**< Reference to the X-axis value of the joystick. */
  volatile uint8_t
      &stick_y; /**< Reference to the Y-axis value of the joystick. */
  volatile uint8_t
      &stick_p; /**< Reference to the pressure value of the joystick. */
  volatile uint8_t &batt_val;            /**< Reference to the battery value. */
  unsigned long &last_data_receive_time; /**< Time of the last data received. */
  uint8_t footer = 0x0d;

  /**
   * @brief Constructor for BLEReceivingData.
   * @param rx_flag Flag indicating if data is being received.
   * @param rm_index Index of the received data.
   * @param rm_data Array to store the received data.
   * @param stick_x Reference to the X-axis value of the joystick.
   * @param stick_y Reference to the Y-axis value of the joystick.
   * @param stick_p Reference to the pressure value of the joystick.
   * @param batt_val Reference to the battery value.
   * @param last_data_receive_time Time of the last data received.
   */
  BLEReceivingData(bool &rx_flag, uint8_t &rm_index, uint8_t (&rm_data)[6],
                   volatile uint8_t &stick_x, volatile uint8_t &stick_y,
                   volatile uint8_t &stick_p, volatile uint8_t &batt_val,
                   unsigned long &last_data_receive_time)
      : rx_flag(rx_flag), rm_index(rm_index), rm_data(rm_data),
        stick_x(stick_x), stick_y(stick_y), stick_p(stick_p),
        batt_val(batt_val), last_data_receive_time(last_data_receive_time) {}
};

struct BLEReceivingMACData {
  uint8_t header = 0x01;
  bool &rx_flag; /**< Flag indicating if data is being received. */
  bool &mac_ok;  /**< Flag indicating if the MAC address is valid. */
  uint8_t
      &pairing_state; /**< Flag indicating if the pairing button is pressed. */
  uint8_t &rm_index;  /**< Index of the received data. */
  uint8_t (&rm_data_mac)[10];  /**< Array to store the received data. */
  uint8_t (&connected_mac)[6]; /**< Array to store the received data. */
  uint8_t footer = 0x0d;

  /**
   * @brief Constructor for BLEReceivingMACData.
   * @param rx_flag Flag indicating if data is being received.
   * @param mac_ok Flag indicating if the MAC address is valid.
   * @param pairing_state Flag indicating if the pairing button is pressed.
   * @param rm_index Index of the received data.
   * @param rm_data_mac Array to store the received data.
   * @param connected_mac Array to store the received data.
   */
  BLEReceivingMACData(bool &rx_flag, bool &mac_ok, uint8_t &pairing_state,
                      uint8_t &rm_index, uint8_t (&rm_data_mac)[10],
                      uint8_t (&connected_mac)[6])
      : rx_flag(rx_flag), mac_ok(mac_ok), pairing_state(pairing_state),
        rm_index(rm_index), rm_data_mac(rm_data_mac),
        connected_mac(connected_mac) {}
};

void Standard_BLE_connection_Process();
void BLE_Send_Process(BLETransmissionData &ble_transmission_data);
void BLEReceiveProcess(BLEReceivingData &ble_receiving_data);
void BLE_MAC_Receive_Process(BLEReceivingMACData &ble_receiving_mac_data);
void BLEReceiveCheck(BLEReceivingData &ble_receiving_data,
                     BLEReceivingMACData &ble_receiving_mac_data,
                     uint8_t &pairing_button_state);
void BLE_MAC_Send_Process(uint8_t (&mac5)[6], bool &mac_ok,
                          uint8_t pairing_state);
void BLE_MAC_ReadBack_Process(uint8_t (&connected_mac)[6], bool &mac_ok,
                              uint8_t pairing_state);
void Pairing_Process(uint8_t (&mac5)[6], uint8_t (&rm_data_mac)[10],
                     uint8_t (&connected_mac)[6], uint8_t &pairing_button_state,
                     uint8_t &pairing_state, bool &mac_ok);
void reconnectToDevice();

#endif // BLE_PROCESSING_H
