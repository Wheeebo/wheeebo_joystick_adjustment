#include "data/ble/ble_processing.h"
#include "constants.h"
#include <BluetoothSerial.h>

void Standard_BLE_connection_Process(BluetoothSerial &SerialBT,
                                     bool &connected) {
  // Original BLE connection with Device Namme
  SerialBT.begin(DEVICE_NAME_TX, true); // true: Master. false: Slave Mode.
  connected = SerialBT.connect(DEVICE_NAME_RX);

  // Confirmation for BLE connection
  if (connected) {

  } else {
    Serial.println("Disconnected. Retrying connection...");
    unsigned long startTime = millis();
    // Retry BLE connection
    while (!connected) {
      connected = SerialBT.connect();
      delay(1000);
      // Timeout proccess
      if (millis() - startTime > 10000) { // 10sec timeout
        Serial.println("Connection timeout!");
        Serial.println("DeepsleepMode...");
        esp_sleep_enable_ext0_wakeup(POWER_BUTTON, LOW);
        esp_deep_sleep_start();
        // break;
      }
    }
  }
}

void BLE_Send_Process(BluetoothSerial &SerialBT, ControllerData &data) {
  // Transmit Data (BLE)
  SerialBT.write(data.header);
  SerialBT.write((uint8_t)data.stick_x);
  SerialBT.write((uint8_t)data.stick_y);
  SerialBT.write(data.stick_p);
  SerialBT.write(data.batt_val); // Remote Controller Battery Voltage
  SerialBT.write(data.footer);
}

void BLE_MAC_Send_Process(BluetoothSerial &SerialBT, MacData &data) {
  // Transmit Data (BLE)
  SerialBT.write(data.header);
  SerialBT.write(data.mac5[0]);
  SerialBT.write(data.mac5[1]);
  SerialBT.write(data.mac5[2]);
  SerialBT.write(data.mac5[3]);
  SerialBT.write(data.mac5[4]);
  SerialBT.write(data.mac5[5]);
  SerialBT.write(data.mac_ok);
  SerialBT.write(data.pairing_state);
  SerialBT.write(data.footer);
}

void BLE_Receive_Process(BluetoothSerial &SerialBT,
                         ControllerReceiveData &data) {
  // Processing on receipt of SPP
  uint8_t rx_val = SerialBT.read();

  // Analysis of received data
  if (rx_val == data.header && !data.rx_flag) {
    // In case of DATA start flag is recognized
    // Serial.println(":S");
    data.rx_flag = true;
    data.rm_index = 0;

  } else if (rx_val == data.footer && data.rm_index == 10) {
    // Stores data from array when end flag is recognized
    // Serial.println(":E");
    // stick_x = rm_data[0];
    // stick_y = rm_data[1];
    // stick_p = rm_data[2];
    // batt_val = rm_data[3];

    data.rx_flag = false;
    data.last_data_receive_time = millis();

    // digitalWrite(LED_2, !digitalRead(LED_2));
    // delay(1);

  } else if (data.rm_index > 9) {
    // Processing when data is missing
    data.rx_flag = false;
    data.rm_index = 0;

  } else {
    // Stores data temporary
    // Serial.print(":D ");
    // Serial.println(rm_index);
    data.rm_data[data.rm_index] = rx_val;
    data.rm_index++;
  }
}

void BLE_MAC_Receive_Process(BluetoothSerial &SerialBT, MacReceiveData &data) {
  // Processing on receipt of SPP
  uint8_t rx_val = SerialBT.read();

  // Analysis of received data
  if (rx_val == data.header && !data.rx_flag) {
    // In case of DATA start flag is recognized
    // Serial.println(":S");
    data.rx_flag = true;
    data.rm_index = 0;
    data.mac_rx_end = false;

  } else if (rx_val == data.footer && data.rm_index == 8) {
    // Stores data from array when end flag is recognized
    // Serial.println(":E");
    if (data.mac_rx_end == false) {
      data.connected_mac[0] = data.rm_data_mac[0];
      data.connected_mac[1] = data.rm_data_mac[1];
      data.connected_mac[2] = data.rm_data_mac[2];
      data.connected_mac[3] = data.rm_data_mac[3];
      data.connected_mac[4] = data.rm_data_mac[4];
      data.connected_mac[5] = data.rm_data_mac[5];
      data.mac_ok = data.rm_data_mac[6];
      data.pairing_state = data.rm_data_mac[7];
      data.mac_rx_end = true;
    }
    data.rx_flag = false;
    // last_data_receive_time = millis();
    // digitalWrite(LED_2, !digitalRead(LED_2));
    // delay(1);

  } else if (data.rm_index > 7) {
    // Processing when data is missing
    data.rx_flag = false;
    data.rm_index = 0;

  } else {
    // Stores data temporary
    // Serial.print(":D ");
    // Serial.println(rm_index);
    data.rm_data_mac[data.rm_index] = rx_val;
    data.rm_index++;
  }
}