#ifndef BLE_PROCESSING_H
#define BLE_PROCESSING_H

#include <Arduino.h>
#include <BluetoothSerial.h>

struct ControllerData {
    uint8_t header = 0x01;
    int& stick_x;
    int& stick_y;
    uint8_t& stick_p;
    int8_t& batt_val;  // Remote Controller Battery Voltage
    uint8_t footer = 0x0d;

    ControllerData(int& x, int& y, uint8_t& p, int8_t& batt)
        : stick_x(x), stick_y(y), stick_p(p), batt_val(batt) {}
};

struct MacData {
    uint8_t header = 0x01;
    uint8_t (&mac5)[6];
    bool& mac_ok;
    uint8_t& pairing_state;
    uint8_t footer = 0x0d;

    MacData(uint8_t (&mac)[6], bool& ok, uint8_t& state)
        : mac5(mac), mac_ok(ok), pairing_state(state) {}
};

struct ControllerReceiveData {
    uint8_t header = 0x01;
    bool& rx_flag;
    uint8_t& rm_index;
    unsigned long& last_data_receive_time;
    uint8_t (&rm_data)[12];
    uint8_t footer = 0x0d;

    ControllerReceiveData(bool& flag, uint8_t& index, unsigned long& time, uint8_t (&data)[12])
        : rx_flag(flag), rm_index(index), last_data_receive_time(time), rm_data(data) {}
};

struct MacReceiveData {
    uint8_t header = 0x01;
    bool& rx_flag;
    bool& mac_rx_end;
    bool& mac_ok;
    uint8_t& rm_index;
    uint8_t& pairing_state;
    uint8_t (&connected_mac)[6];
    uint8_t (&rm_data_mac)[10];
    uint8_t footer = 0x0d;

    MacReceiveData(bool& flag, bool& end, bool& ok, uint8_t& index, uint8_t& state, uint8_t (&mac)[6], uint8_t (&data)[10])
        : rx_flag(flag), mac_rx_end(end), mac_ok(ok), rm_index(index), pairing_state(state), connected_mac(mac), rm_data_mac(data) {}
};

void Standard_BLE_connection_Process(BluetoothSerial& SerialBT, bool& connected);
void BLE_Send_Process(BluetoothSerial& SerialBT, ControllerData& data);
void BLE_MAC_Send_Process(BluetoothSerial& SerialBT, MacData& data);
void BLE_Receive_Process(BluetoothSerial& SerialBT, ControllerReceiveData& data);
void BLE_MAC_Receive_Process(BluetoothSerial& SerialBT, MacReceiveData& data);

#endif  // BLE_PROCESSING_H