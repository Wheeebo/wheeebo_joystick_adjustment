// #include "drone/include/data/ble/ble_processing.h"
// #include "drone/include/constants.h"
// #include <BluetoothSerial.h>

// BluetoothSerial serial_bt;
// bool mac_rx_end = false;

// void Standard_BLE_connection_Process() {
//   // Bluetooth Connection Settings
//   serial_bt.begin(
//       DEVICE_NAME_RX,
//       false); // Bluetooth device name // true: Master. false: Slave Mode.
// }

// void BLE_Send_Process(BLETransmissionData &ble_transmission_data) {
//   // Transmit Data (BLE)
//   // Serial.println("BLE Send");
//   serial_bt.write(ble_transmission_data.header);
//   serial_bt.write(ble_transmission_data.mt1_val); // mt1_val
//   serial_bt.write(ble_transmission_data.mt2_val); // mt2_val
//   serial_bt.write(digitalRead(BRAKE_ESC_LR));
//   serial_bt.write(ble_transmission_data.Battery_SOC); // Main Battery SOC
//   serial_bt.write(
//       ble_transmission_data.Battery_Current_byte); // Main Battery Current
//   serial_bt.write(ble_transmission_data.motorSpeed8bit_R);
//   serial_bt.write(ble_transmission_data.motorSpeed8bit_L);
//   serial_bt.write(ble_transmission_data.current_INA_1_byte);
//   serial_bt.write(ble_transmission_data.current_INA_2_byte);
//   serial_bt.write(ble_transmission_data.thermistor_value_byte);
//   serial_bt.write(ble_transmission_data.footer);
// }

// void BLEReceiveProcess(BLEReceivingData &ble_receiving_data) {

//   // Processing on receipt of SPP
//   uint8_t rx_val = serial_bt.read();

//   // Analysis of received data
//   if (rx_val == ble_receiving_data.header && !ble_receiving_data.rx_flag) {
//     // In case of DATA start flag is recognized
//     // Serial.println(":S");
//     ble_receiving_data.rx_flag = true;
//     ble_receiving_data.rm_index = 0;

//   } else if (rx_val == ble_receiving_data.footer &&
//              ble_receiving_data.rm_index == 4) {
//     // Stores data from array when end flag is recognized
//     // Serial.println(":E");
//     ble_receiving_data.stick_x = ble_receiving_data.rm_data[0];
//     ble_receiving_data.stick_y = ble_receiving_data.rm_data[1];
//     ble_receiving_data.stick_p = ble_receiving_data.rm_data[2];
//     ble_receiving_data.batt_val = ble_receiving_data.rm_data[3];

//     ble_receiving_data.rx_flag = false;
//     ble_receiving_data.last_data_receive_time = millis();

//     digitalWrite(LED_4, !digitalRead(LED_4));
//     delay(1);

//   } else if (ble_receiving_data.rm_index > 3) {
//     // Serial.print(":P ");
//     // Processing when data is missing
//     ble_receiving_data.rx_flag = false;
//     ble_receiving_data.rm_index = 0;

//   } else {
//     // Stores data temporary
//     // Serial.print(":D ");
//     // Serial.println(ble_receiving_data.rm_index);
//     ble_receiving_data.rm_data[ble_receiving_data.rm_index] = rx_val;
//     ble_receiving_data.rm_index++;
//   }
// }

// void BLE_MAC_Receive_Process(BLEReceivingMACData &ble_receiving_mac_data) {
//   // Processing on receipt of SPP
//   uint8_t rx_val = serial_bt.read();

//   // Analysis of received data
//   if (rx_val == ble_receiving_mac_data.header &&
//       !ble_receiving_mac_data.rx_flag) {
//     // In case of DATA start flag is recognized
//     // Serial.println(":S");
//     ble_receiving_mac_data.rx_flag = true;
//     ble_receiving_mac_data.rm_index = 0;
//     mac_rx_end = false;

//   } else if (rx_val == ble_receiving_mac_data.footer &&
//              ble_receiving_mac_data.rm_index == 8) {
//     // Stores data from array when end flag is recognized
//     // Serial.println(":E");
//     if (mac_rx_end == false) {
//       ble_receiving_mac_data.connected_mac[0] =
//           ble_receiving_mac_data.rm_data_mac[0];
//       ble_receiving_mac_data.connected_mac[1] =
//           ble_receiving_mac_data.rm_data_mac[1];
//       ble_receiving_mac_data.connected_mac[2] =
//           ble_receiving_mac_data.rm_data_mac[2];
//       ble_receiving_mac_data.connected_mac[3] =
//           ble_receiving_mac_data.rm_data_mac[3];
//       ble_receiving_mac_data.connected_mac[4] =
//           ble_receiving_mac_data.rm_data_mac[4];
//       ble_receiving_mac_data.connected_mac[5] =
//           ble_receiving_mac_data.rm_data_mac[5];
//       ble_receiving_mac_data.mac_ok = ble_receiving_mac_data.rm_data_mac[6];
//       ble_receiving_mac_data.pairing_state =
//           ble_receiving_mac_data.rm_data_mac[7];
//       mac_rx_end = true;
//     }
//     ble_receiving_mac_data.rx_flag = false;
//     // last_data_receive_time = millis();
//     // digitalWrite(LED_2, !digitalRead(LED_2));
//     // delay(1);

//   } else if (ble_receiving_mac_data.rm_index > 7) {
//     // Processing when data is missing
//     ble_receiving_mac_data.rx_flag = false;
//     ble_receiving_mac_data.rm_index = 0;

//   } else {
//     // Stores data temporary
//     // Serial.print(":D ");
//     // Serial.println(ble_receiving_mac_data.rm_index);
//     ble_receiving_mac_data.rm_data_mac[ble_receiving_mac_data.rm_index] =
//         rx_val;
//     ble_receiving_mac_data.rm_index++;
//   }
// }

// void BLE_MAC_Send_Process(uint8_t (&mac5)[6], bool &mac_ok,
//                           uint8_t pairing_state) {
//   // Transmit Data (BLE)
//   serial_bt.write(0x01);
//   serial_bt.write(mac5[0]);
//   serial_bt.write(mac5[1]);
//   serial_bt.write(mac5[2]);
//   serial_bt.write(mac5[3]);
//   serial_bt.write(mac5[4]);
//   serial_bt.write(mac5[5]);
//   serial_bt.write(mac_ok);
//   serial_bt.write(pairing_state);
//   serial_bt.write(0x0d);
// }

// void BLE_MAC_ReadBack_Process(uint8_t (&connected_mac)[6], bool &mac_ok,
//                               uint8_t pairing_state) {
//   // Transmit Data (BLE)
//   serial_bt.write(0x01);
//   serial_bt.write(connected_mac[0]);
//   serial_bt.write(connected_mac[1]);
//   serial_bt.write(connected_mac[2]);
//   serial_bt.write(connected_mac[3]);
//   serial_bt.write(connected_mac[4]);
//   serial_bt.write(connected_mac[5]);
//   serial_bt.write(mac_ok);
//   serial_bt.write(pairing_state);
//   serial_bt.write(0x0d);
// }

// void BLEReceiveCheck(BLEReceivingData &ble_receiving_data,
//                      BLEReceivingMACData &ble_receiving_mac_data,
//                      uint8_t &pairing_button_state) {
//   if (serial_bt.available()) {
//     if (pairing_button_state == LOW) {
//       BLEReceiveProcess(ble_receiving_data);
//     } else if (pairing_button_state == HIGH) {
//       BLE_MAC_Receive_Process(ble_receiving_mac_data);
//     } else {
//     }
//   }
// }

// void Pairing_Process(uint8_t (&mac5)[6], uint8_t (&rm_data_mac)[10],
//                      uint8_t (&connected_mac)[6], uint8_t
//                      &pairing_button_state, uint8_t &pairing_state, bool
//                      &mac_ok) {

//   if ((pairing_button_state == HIGH)) {
//     // If the pairing button is pressed, begin pairing

//     if (pairing_state == 0) {
//       Serial.println("Pairing button pressed. Starting pairing process...");
//       Serial.println("Pairing_state:" + String(pairing_state));
//       Standard_BLE_connection_Process();

//     } else if (pairing_state == 1) {
//       Serial.println("Pairing_state:" + String(pairing_state));

//       pairing_state = pairing_state + 1;
//       mac_ok = LOW;
//       BLE_MAC_Send_Process(mac5, mac_ok, pairing_state);

//     } else if ((pairing_state == 3) && (mac_rx_end == true)) {
//       Serial.println("Pairing_state:" + String(pairing_state));

//       if ((connected_mac[0] == mac5[0]) && (connected_mac[1] == mac5[1]) &&
//           (connected_mac[2] == mac5[2]) && (connected_mac[3] == mac5[3]) &&
//           (connected_mac[4] == mac5[4]) && (connected_mac[5] == mac5[5])) {

//         pairing_state = pairing_state + 1;
//         mac_ok = HIGH;
//         BLE_MAC_Send_Process(mac5, mac_ok, pairing_state);

//         pairing_state = pairing_state + 1;

//       } else {

//         mac_ok = LOW;
//         BLE_MAC_Send_Process(mac5, mac_ok, pairing_state);
//       }
//     } else if (pairing_state == 5) {
//       Serial.println("pairing_state:" + String(pairing_state));

//       connected_mac[0] = 0;
//       connected_mac[1] = 0;
//       connected_mac[2] = 0;
//       connected_mac[3] = 0;
//       connected_mac[4] = 0;
//       connected_mac[5] = 0;
//       mac_ok = LOW;

//       // BLE_MAC_Send_Process();
//       // debug_print();

//       pairing_button_state == LOW;
//       Serial.println("Connected Succesfully!");
//       ESP.restart();
//     }

//   } else {
//     pairing_state = 0;
//     mac_ok = LOW;
//   }
// }

// void reconnectToDevice() {
//   if (!serial_bt.begin(DEVICE_NAME_RX, false)) {
//     Serial.println("An error occurred initializing Bluetooth");
//     return;
//   }

//   // MACアドレスを数値配列に変換する
//   // uint8_t macArray[6];
//   // sscanf(mac.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx", &macArray[0],
//   // &macArray[1], &macArray[2], &macArray[3], &macArray[4], &macArray[5]);

//   // 接続を試みる
//   /*if (serial_bt.connect(macArray)) {
//     Serial.println("Reconnected successfully.");
//   } else {
//     Serial.println("Failed to reconnect.");
//   }*/
// }