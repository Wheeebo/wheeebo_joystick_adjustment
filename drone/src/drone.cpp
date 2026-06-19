/*
 *  Board Manager ESP32 Arduino 1.0.6
 *
 https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json

  Board: -> Generic ESP32 Dev Module
  Upload Speed: -> 921600
  CPU Frequency: -> 240 MHz(WiFi/BT)
  Flash Frequency: -> 80 MHz
  Flash Mode: -> QIO
  Flash Size: -> 4MB (32Mb)
  Partition Scheme: -> Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)
  Core Debug Level: -> None
  PSRAM: -> Disabled
*/
#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>

#include <ESP32Servo.h>
#include <HardwareSerial.h>
#include <Wire.h>
// #include <CAN.h>
#include "drone/include/common/common_functions.h"
#include "drone/include/constants.h"
#include "drone/lib/BM1422AGMV/BM1422AGMV.h"
#include <math.h> // exp関数のために必要

#include "driver/gpio.h"
#include "driver/twai.h"

#include "drone/include/application/mainStateMachine.h"
#include "drone/include/data/ble/ble_processing.h"
#include "drone/include/hardware/chipHardware.h"
#include "drone/include/hardware/motor_hardware.h"
#include "drone/include/middleware/joystick_mapping.h"

#define PRINT_EEPROM_CONTENTS false

CommonFunctions commonFunctions;

hw_timer_t *timer = NULL;

void IRAM_ATTR resetModule() // Watchdog timer
{
  ets_printf("Watchdog Timeout Reboot\n");
  esp_restart();
}

BLEScan *pBLEScan;
class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    Serial.print("RSSI: ");
    Serial.println(advertisedDevice.getRSSI());
  }
};

// 期待される値の定義
struct RegisterData {
  uint16_t address;
  uint32_t expectedValue;
};

// 期待される値のリスト
RegisterData expectedValues[] = {
    {0x00000080, 0x20C00046}, // ISD_CONFIG
    //{0x00000082, 0x1D146E98}, // MOTOR_STARTUP1
    {0x00000082, 0x1D156E98}, // MOTOR_STARTUP1
    //{0x00000082, 0x1D166E98}, // MOTOR_STARTUP1
    //{0x00000084, 0x17388300}, // MOTOR_STARTUP2
    {0x00000084, 0x25388300}, // MOTOR_STARTUP2
    //{0x00000084, 0x27388300}, // MOTOR_STARTUP2
    //{0x00000084, 0x2724C380}, // MOTOR_STARTUP2
    {0x00000086, 0x071E1600}, // CLOSED_LOOP1
    {0x00000088, 0x03AA52B8}, // CLOSED_LOOP2
    //{0x00000088, 0x03AA49B8}, // CLOSED_LOOP2
    {0x0000008A, 0x34C92000}, // CLOSED_LOOP3
    {0x0000008C, 0x00168947}, // CLOSED_LOOP4
    {0x0000008E, 0x07F07F01}, // CONST_SPEED
    {0x00000090, 0x0A500280}, // CONST_PWR
    //{0x00000092, 0x778A6327}, // FAULT_CONFIG1
    //{0x00000092, 0x778A6324}, // FAULT_CONFIG1
    //{0x00000094, 0x75E72BDA}, // FAULT_CONFIG2
    //{0x00000094, 0x75072BDA}, // FAULT_CONFIG2
    {0x00000092, 0x778A634F}, // FAULT_CONFIG1  20240425
    {0x00000094, 0x05E72BDA}, // FAULT_CONFIG2  20240425
    {0x00000096, 0x24DB7200}, // 150_DEG_TWO_PH_PROFILE
    {0x00000098, 0x48DB6946}, // 150_DEG_THREE_PH_PROFILE
    {0x0000009A, 0x6DAD6E12}, // REF_PROFILES1
    {0x0000009C, 0x497999B9}, // REF_PROFILES2
    {0x0000009E, 0x76263608}, // REF_PROFILES3
    {0x000000A0, 0x007F8000}, // REF_PROFILES4
    {0x000000A2, 0x40000000}, // REF_PROFILES5
    {0x000000A4, 0x007F8000}, // REF_PROFILES6
    {0x000000A6, 0x20600002}, // PIN_CONFIG1
    //{ 0x000000A8, 0x3E1020A9 },  // PIN_CONFIG2 (Target ID = 0x61)
    //{ 0x000000A8, 0x3E0020A9 },  // PIN_CONFIG2 (Target ID = 0x60)
    {0x000000AA, 0x27104006}, // DEVICE_CONFIG (Stanby Mode = 0x27104008, Sleep
                              // Mode = 0x27104808)
    //{0x000000AC, 0x000680FF}, // GD_CONFIG1
    {0x000000AC, 0x0005837B}, // GD_CONFIG1   20240425
    {0x000000AE, 0x00000000}, // GD_CONFIG2
};

BM1422AGMV bm1422a(BM1422AGMV_ADDR_LOW);
void geomagnetic_sensor_initialize();
void Reading_geomagnetic_sensor();
void geomagnetic_sensor_bias_update(double x, double y, double z);
void wait_time(uint32_t delay_time);
void error_func(int32_t result);

double bias_x = 0;
double bias_y = 0;
double bias_z = 0;
double bias_r = 1;
double lr = 0.00001; // learning rate
double f = 0;        // residual = (xi-x)^2 + (yi-y)^2 + (zi-z)^2 - r^2
double dx = 0, dy = 0, dz = 0; //
double angle;

int32_t result;
float32 version;
float32 mag[BM1422AGMV_DATA_SIZE];

void CAN_Heartbeat_from_ESP32();
void Reading_CAN();
void CAN_Data_Assign();
void CAN_Serial_Monitor();
uint8_t rxBuf0[8];
uint8_t rxBuf1[8];
uint8_t rxBuf2[8];
uint8_t rxBuf3[8];
uint8_t rxBuf4[8];
uint8_t rxBuf5[8];
uint8_t rxBuf6[8];
uint8_t rxBuf7[8];
uint8_t rxBuf8[8];
uint8_t rxBuf9[8];
uint8_t rxBuf10[8];
uint8_t rxBuf11[8];
uint8_t rxBuf12[8];

uint16_t RX_ID_0 = 0x720;
uint16_t RX_ID_1 = 0x1A0;
uint16_t RX_ID_2 = 0x1A1;
uint16_t RX_ID_3 = 0x1A2;
uint16_t RX_ID_4 = 0x2A0;
uint16_t RX_ID_5 = 0x2A1;
uint16_t RX_ID_6 = 0x2A2;
uint16_t RX_ID_7 = 0x3A0;
uint16_t RX_ID_8 = 0x3A1;
uint16_t RX_ID_9 = 0x3A2;
uint16_t RX_ID_10 = 0x4A0;
uint16_t RX_ID_11 = 0x4A1;
uint16_t RX_ID_12 = 0x4A2;

uint16_t RX_XNOR = RX_ID_2 ^ RX_ID_3 ^ RX_ID_4;

uint32_t Battery_SafetyStat;
uint32_t Battery_PFStat;
uint32_t Battery_SafetyAlert;
uint32_t Battery_PFAlert;
// uint16_t Battery_Temp;
int16_t Battery_Temp;
uint16_t Battery_Voltage;
int16_t Battery_Current;
int16_t Battery_Ave_Current;
uint16_t Battery_SOC;
uint16_t Battery_SOH;
uint32_t Battery_RTC;
uint16_t Battery_C4_Voltage;
uint16_t Battery_C3_Voltage;
uint16_t Battery_C2_Voltage;
uint16_t Battery_C1_Voltage;
uint16_t Battery_RunTimeEmpty;
uint16_t Battery_AverageTimeToEmpty;
uint16_t Battery_ManufacturerDate;
uint16_t Battery_SerialNumber;
uint16_t Battery_CycleCount;

volatile uint8_t stick_x = 128, stick_y = 128;
unsigned long constant_Loop1 = 0, constant_Loop2 = 0, constant_Loop3 = 0,
              constant_Loop4 = 0;

byte Battery_Current_byte;
byte thermistor_value_byte;
byte motorSpeed8bit;
byte motorSpeed8bit_R;
byte motorSpeed8bit_L;

const float minTempValue = -20.0; // 予想される最小の温度値
const float maxTempValue = 100.0; // 予想される最大の温度値
const float min_speed = 0;
const float max_speed = 1000;

float Get_Thermistor_Value() {
  const int numReadings = 1; // 平均化のための読み取り回数
  int readings[numReadings]; // 読み取り値を保存する配列
  int total = 0;             // 読み取り値の合計
  int average = 0;           // 読み取り値の平均

  // 複数回の読み取りを行い、平均値を計算
  for (int i = 0; i < numReadings; i++) {
    readings[i] = analogRead(THERMISTOR);
    total += readings[i];
    // delay(1);  // 短いディレイで次の読み取りまでの間隔を作る
  }
  average = total / numReadings;

  // 平均値を変換式に適用
  float thermistor_value = -0.0396 * average + 114.53;

  // 温度値を8ビットのデータに変換
  thermistor_value_byte =
      commonFunctions.floatToByte(thermistor_value, minTempValue, maxTempValue);

  MainStateMachine::setThermistor_value_byte(thermistor_value_byte);

  return thermistor_value;
}

uint32_t readRegister(uint16_t address, uint16_t regAddress) {
  // 1. 送信フェーズ: ターゲットアドレスとコントロールワードを送信
  Wire.beginTransmission(address);
  Wire.write(
      0x90); // Control Word0 (OP_R/W = 1, CRC_EN = 0, DLEN = 01, MEM_SEC = 0)
  Wire.write(0x00);              // Control Word1 (MEM_PAGE = 0)
  Wire.write(regAddress & 0xFF); // Control Word2 (MEM_ADDR)
  byte error = Wire.endTransmission(
      false); // リピーテッドスタートを使用してトランスミッションを終了
  // byte error = Wire.endTransmission();  // リピーテッドスタートを使用しない
  if (error) {
    Serial.print("Error during transmission: ");
    Serial.println(error);
    return 0xFFFFFFFF; // エラーコード
  }

  // 2. 受信フェーズ: データをリクエストして読み取る
  Wire.requestFrom((uint16_t)address, (uint8_t)4);
  if (Wire.available() < 4) {
    Serial.println("Not enough data available.");
    return 0xFFFFFFFF; // エラーを示す特定の値として使用
  }

  uint32_t data = Wire.read();
  data |= Wire.read() << 8;
  data |= Wire.read() << 16;
  data |= Wire.read() << 24;

  return data;
}

bool writeRegister(uint16_t address, uint16_t regAddress, uint32_t value) {
  Wire.beginTransmission(address);
  Wire.write(
      0x10); // Control Word0 (OP_R/W = 0, CRC_EN = 0, DLEN = 01, MEM_SEC = 0)
  Wire.write(0x00);              // Control Word1 (MEM_PAGE = 0)
  Wire.write(regAddress & 0xFF); // Control Word2 (MEM_ADDR)

  // データの下位バイトから順に送信
  Wire.write(value & 0xFF);
  Wire.write((value >> 8) & 0xFF);
  Wire.write((value >> 16) & 0xFF);
  Wire.write(value >> 24);

  byte error = Wire.endTransmission();

  if (error) {
    Serial.print("Error during writeRegister transmission to address 0x");
    Serial.println(address, HEX);
    Serial.print("Error code: ");
    Serial.println(error);
    return false; // エラーが発生した場合はfalseを返す
  }
  // EEPROMへの書き込みが正しく行われたかを確認
  uint32_t writtenValue = readRegister(address, regAddress);
  if (writtenValue != value) {
    Serial.print("Failed to write to address 0x");
    Serial.println(regAddress, HEX);
    return false;
  }
  return true; // 正常終了の場合はtrueを返す
}

void printMotorSpeedAndBusCurrent(uint16_t address) {
  // MOTOR_SPEEDの読み取り
  uint32_t motorSpeedData = readRegister(address, SYS_STATUS2_ADDR);
  // DC_BUS_CURRの読み取り
  uint32_t dcBusCurrData = readRegister(address, SYS_STATUS3_ADDR);
  // MOTOR_SPEED_PUの読み取り
  // uint32_t motorSpeedPUData = readRegister(address, MOTOR_SPEED_PU_ADDR);
  // DC_BUS_POWER_PUの読み取り
  // uint32_t dcBusPowerPUData = readRegister(address, DC_BUS_POWER_PU_ADDR);

  // エラーチェック
  if (motorSpeedData == 0xFFFFFFFF ||
      dcBusCurrData == 0xFFFFFFFF /*|| motorSpeedPUData == 0xFFFFFFFF */
      /*|| dcBusPowerPUData == 0xFFFFFFFF*/) {
    Serial.println("Error reading data from device.");
    return;
  }

  // MOTOR_SPEEDは下位16ビットに格納されている
  uint16_t motorSpeed = motorSpeedData & 0xFFFF;

  // 16ビットデータを8ビットに変換
  // motorSpeed8bit = motorSpeed >> 8;

  // 電気的Hzに変換
  float electricalHz = motorSpeed / 10.0;
  motorSpeed8bit =
      commonFunctions.floatToByte(electricalHz, min_speed, max_speed);

  // MOTOR_SPEED_PUからの速度計算
  // float motorSpeedFromPU = (motorSpeedPUData / 230.0) * 3800;

  // DC_BUS_CURRは上位16ビットに格納されている
  uint16_t dcBusCurr = (dcBusCurrData >> 16) & 0xFFFF;
  // アンペアに変換
  float currentAmps = dcBusCurr / 256.0;

  // DC_BUS_POWER_PUからの電力計算
  // float inputPower = (dcBusPowerPUData / 230.0) * 390;

  /*
  // デバッグプリント
  Serial.print("Motor Speed for 0x" + String(address, HEX) + ": ");
  Serial.print(electricalHz, 1);  // 小数点以下2桁まで表示
  Serial.print(" Electrical Hz, ");
  //Serial.print("Motor Speed from PU: ");
  //Serial.print(motorSpeedFromPU, 1);  // 小数点以下2桁まで表示
  //Serial.print(" Hz, ");
  Serial.print("DC Bus Current for 0x" + String(address, HEX) + ": ");
  Serial.print(currentAmps, 3);  // 小数点以下2桁まで表示
  Serial.println(" Amps, ");
  //Serial.print("Input Power: ");
  //Serial.print(inputPower, 2);  // 小数点以下2桁まで表示
  //Serial.println(" Watts");
  */
}

void checkAndClearFault(uint16_t address, uint8_t nFAULT_PIN) {
  int nFAULT_status = digitalRead(nFAULT_PIN);

  if (nFAULT_status == LOW) {
    // digitalWrite(DRVOFF_ESC_LR, HIGH); // ドライバをオフにする

    // エラーレジスタの内容を読み取る
    uint32_t algo_ctrl1_value = readRegister(address, ALGO_CTRL1_ADDRESS);
    uint32_t gateDriverFault = readRegister(address, GATE_DRIVER_FAULT_STATUS);
    uint32_t controllerFault = readRegister(address, CONTROLLER_FAULT_STATUS);

    algo_ctrl1_value |= (1 << 29); // 29bit目をセットしてエラーをクリア
    writeRegister(address, ALGO_CTRL1_ADDRESS, algo_ctrl1_value);

    // エラーレジスタの内容をシリアルモニタに表示
    Serial.print("Fault detected and cleared for address: 0x");
    Serial.println(address, HEX);
    Serial.print("GATE_DRIVER_FAULT_STATUS: 0x");
    Serial.println(gateDriverFault, HEX);
    Serial.print("CONTROLLER_FAULT_STATUS: 0x");
    Serial.println(controllerFault, HEX);

    // GATE_DRIVER_FAULT_STATUS のエラービットの説明
    if (gateDriverFault & (1 << 31))
      Serial.println("Gate Driver Fault detected.");
    if (gateDriverFault & (1 << 30))
      Serial.println("Power On detected.");
    if (gateDriverFault & (1 << 28))
      Serial.println("Overcurrent VDS Fault detected.");
    if (gateDriverFault & (1 << 27))
      Serial.println("Overcurrent Detection Fault detected.");
    if (gateDriverFault & (1 << 26))
      Serial.println("Bootstrap UV Protection Status detected.");
    if (gateDriverFault & (1 << 25))
      Serial.println("GVDD UV Fault Status detected.");
    if (gateDriverFault & (1 << 24))
      Serial.println("Power Overvoltage Protection Status detected.");

    // CONTROLLER_FAULT_STATUS のエラービットの説明
    if (controllerFault & (1 << 31))
      Serial.println("Controller Fault detected.");
    if (controllerFault & (1 << 29))
      Serial.println("IPD Frequency Fault detected.");
    if (controllerFault & (1 << 28))
      Serial.println("IPD T1 Fault detected.");
    if (controllerFault & (1 << 23))
      Serial.println("Abnormal Speed Motor Lock detected.");
    if (controllerFault & (1 << 22))
      Serial.println("Loss of Sync detected.");
    if (controllerFault & (1 << 21))
      Serial.println("No Motor detected.");
    if (controllerFault & (1 << 20))
      Serial.println("Motor Lock detected.");
    if (controllerFault & (1 << 19))
      Serial.println("CBC Current Limit Fault detected.");
    if (controllerFault & (1 << 18))
      Serial.println("Lock Detection Current Limit Fault detected.");
    if (controllerFault & (1 << 17))
      Serial.println("Motor Under Voltage detected.");
    if (controllerFault & (1 << 16))
      Serial.println("Motor Over Voltage detected.");
    if (controllerFault & (1 << 2))
      Serial.println("STL Enabled in EEPROM detected.");
    if (controllerFault & (1 << 1))
      Serial.println("STL Status detected.");

  } else {
    digitalWrite(DRVOFF_ESC_LR, LOW); // ドライバをオンにする
  }
}

bool isDeviceResponding(uint16_t address) {
  // EEPROMのデータをシャドウレジスタに読み込む
  Wire.beginTransmission(address);
  Wire.write(
      0x10); // Control Word0 (OP_R/W = 0, CRC_EN = 0, DLEN = 01, MEM_SEC = 0)
  Wire.write(0x00); // Control Word1 (MEM_PAGE = 0)
  Wire.write(0xE6); // Control Word2 (MEM_ADDR = 0x00E6)
  Wire.write(0x00); // DATAの上位バイト
  Wire.write(0x00); // DATAの次のバイト
  Wire.write(0x00); // DATAの次のバイト
  Wire.write(0x40); // DATAの下位バイト
  if (Wire.endTransmission() != 0) {
    Serial.println("I2C transmission error."); // エラーメッセージ
    return false; // 送信エラーが発生した場合
  }

  // 2. 100ms待機
  delay(100);

  // 3. シャドウレジスタの最初のアドレスを読み取る
  uint32_t data = readRegister(address, 0x000080);
  if (data == 0xFFFFFFFF) { // エラーコードの確認
    return false;           // エラーが発生した場合
  }

  return true; // デバイスが応答した場合
}

void setSleepMode(uint16_t address) {
  writeRegister(address, 0x000000AA, 0x27104808); // Sleep Mode
}

// EEPROMにシャドウレジスタの内容を書き込む関数
void writeToEEPROM(uint16_t address) {
  writeRegister(address, 0x0000E6,
                0x8A500000); // シャドウレジスタの内容をEEPROMに書き込む
  delay(300); // EEPROMの書き込み操作が完了するまで300ms待つ
}

void MCT8329AstartupRoutine() {
  // 0x60と0x61のアドレスのデバイスが存在するか確認
  // 工場出荷時にはどちらのMCT8329Aも0x60(I2C_MCT8329A_LEFT_ADDRESS)であるはず
  bool deviceExists_0x61 = isDeviceResponding(I2C_MCT8329A_RIGHT_ADDRESS);
  bool deviceExists_0x60 = isDeviceResponding(I2C_MCT8329A_LEFT_ADDRESS);

  if (!deviceExists_0x61) {
    Serial.println(
        "Right device is not responding. Attempting Target ID correction.");

    // 1. Target_ID = 0x60のMCT8329Aをスリープモードに移行させる
    setSleepMode(I2C_MCT8329A_LEFT_ADDRESS);
    writeToEEPROM(I2C_MCT8329A_LEFT_ADDRESS);
    Serial.println("Right MCT8329A enters sleep mode.");
    delay(1000); // スリープモードに移行するまで待つ

    // 2. 右側のMCT8329Aをスリープから復帰させる
    digitalWrite(ESC_R, HIGH);
    Serial.println("Right side of MCT8329A wake up.");
    delay(1000); // 復帰を確実にするための待ち時間

    // 3. Target IDを確認して、0x3E1020A9 (Target ID =
    // 0x61)でなければ0x3E1020A9に変更する
    // EEPROMのデータをシャドウレジスタに読み込む
    Wire.beginTransmission(I2C_MCT8329A_LEFT_ADDRESS);
    Wire.write(
        0x10); // Control Word0 (OP_R/W = 0, CRC_EN = 0, DLEN = 01, MEM_SEC = 0)
    Wire.write(0x00); // Control Word1 (MEM_PAGE = 0)
    Wire.write(0xE6); // Control Word2 (MEM_ADDR = 0x00E6)
    Wire.write(0x00); // DATAの上位バイト
    Wire.write(0x00); // DATAの次のバイト
    Wire.write(0x00); // DATAの次のバイト
    Wire.write(0x40); // DATAの下位バイト
    Wire.endTransmission();
    delay(100); // EEPROMの読み取り操作が完了するまで待つ

    uint32_t currentID_R = readRegister(I2C_MCT8329A_LEFT_ADDRESS, 0x000000A8);
    if (currentID_R != 0x3E1020A9) {
      writeRegister(I2C_MCT8329A_LEFT_ADDRESS, 0x000000A8, 0x3E1020A9);
      writeToEEPROM(I2C_MCT8329A_LEFT_ADDRESS);
      delay(100); // 書き込み後の待ち時間
      Serial.println("Right side Target ID is corrected to 0x3E1020A9. Please "
                     "restart the device.");
      while (1)
        ; // 無限ループで止める
    }
    return; // 右側のデバイスの修正が完了したら関数を終了
  }

  if (!deviceExists_0x60) {
    Serial.println(
        "Left device is not responding. Attempting Target ID correction.");

    // 4. MCT8329Aをスリープモードに移行させる
    setSleepMode(I2C_MCT8329A_LEFT_ADDRESS);
    writeToEEPROM(I2C_MCT8329A_LEFT_ADDRESS);
    Serial.println("Left MCT8329A enters sleep mode.");
    delay(1000); // スリープモードに移行するまで待つ

    // 5. 左側のMCT8329Aをスリープから復帰させる
    digitalWrite(ESC_L, HIGH);
    Serial.println("Left side of MCT8329A wake up.");
    delay(1000); // 復帰を確実にするための待ち時間

    // 6. Target IDを確認して、0x3E0020A9 (Target ID =
    // 0x60)でなければ0x3E0020A9に変更する
    // EEPROMのデータをシャドウレジスタに読み込む
    Wire.beginTransmission(I2C_MCT8329A_LEFT_ADDRESS);
    Wire.write(
        0x10); // Control Word0 (OP_R/W = 0, CRC_EN = 0, DLEN = 01, MEM_SEC = 0)
    Wire.write(0x00); // Control Word1 (MEM_PAGE = 0)
    Wire.write(0xE6); // Control Word2 (MEM_ADDR = 0x00E6)
    Wire.write(0x00); // DATAの上位バイト
    Wire.write(0x00); // DATAの次のバイト
    Wire.write(0x00); // DATAの次のバイト
    Wire.write(0x40); // DATAの下位バイト
    Wire.endTransmission();
    delay(100); // EEPROMの読み取り操作が完了するまで待つ

    uint32_t currentID_L = readRegister(I2C_MCT8329A_LEFT_ADDRESS, 0x000000A8);
    if (currentID_L != 0x3E0020A9) {
      writeRegister(I2C_MCT8329A_LEFT_ADDRESS, 0x000000A8, 0x3E0020A9);
      writeToEEPROM(I2C_MCT8329A_LEFT_ADDRESS);
      delay(100); // 書き込み後の待ち時間
      Serial.println("Left side Target ID is corrected to 0x3E0020A9. Please "
                     "restart the device.");
      while (1)
        ; // 無限ループで止める
    }
    return; // 左側のデバイスの修正が完了したら関数を終了
  }
}

// パラメータが変更されたかどうかを示すフラグを追加
bool isParameterChanged = false;

void checkAndWriteIfDifferent(uint16_t address, uint16_t regAddress,
                              uint32_t expectedValue) {
  uint32_t currentValue = readRegister(address, regAddress);
  if (currentValue == 0xFFFFFFFF) { // エラーコードの確認
    Serial.print("Error reading address 0x");
    Serial.println(regAddress, HEX);
    return;
  }
  if (currentValue != expectedValue) {
    if (writeRegister(
            address, regAddress,
            expectedValue)) { // 書き込みが成功した場合のみフラグをセット
      isParameterChanged = true;
    }
    Serial.print("0x" + String(address, HEX) + "Address 0x");
    Serial.print(regAddress, HEX);
    Serial.print(" was corrected. Expected: 0x");
    Serial.print(expectedValue, HEX);
    Serial.print(", Actual: 0x");
    Serial.println(currentValue, HEX);
  }
}

void checkAndCorrectParameters(uint16_t address) {
  for (int i = 0; i < sizeof(expectedValues) / sizeof(RegisterData); i++) {
    checkAndWriteIfDifferent(address, expectedValues[i].address,
                             expectedValues[i].expectedValue);
  }
  // パラメータが変更された場合のみEEPROMへの書き込みを行う
  if (isParameterChanged) {
    writeToEEPROM(address);     // EEPROMに書き込む
    isParameterChanged = false; // フラグをリセット
  }
}

bool MCT8329A_readEEPROM(uint16_t address) {
  // EEPROMのデータをシャドウレジスタに読み込む
  Wire.beginTransmission(address);
  Wire.write(
      0x10); // Control Word0 (OP_R/W = 0, CRC_EN = 0, DLEN = 01, MEM_SEC = 0)
  Wire.write(0x00); // Control Word1 (MEM_PAGE = 0)
  Wire.write(0xE6); // Control Word2 (MEM_ADDR = 0x00E6)
  Wire.write(0x00); // DATAの上位バイト
  Wire.write(0x00); // DATAの次のバイト
  Wire.write(0x00); // DATAの次のバイト
  Wire.write(0x40); // DATAの下位バイト
  Wire.endTransmission();

  delay(100); // EEPROMの読み取り操作が完了するまで待つ
  if(PRINT_EEPROM_CONTENTS) {
    // シャドウレジスタのデータをすべて読み取る
    for (uint16_t addr = 0x000080; addr <= 0x0000AE;
        addr += 2) { // 32ビットの読み取りのため、アドレスは2ステップで増加
      uint32_t data = readRegister(address, addr);
      if (data == 0xFFFFFFFF) { // エラーコードの確認
        return false;           // エラーが発生した場合はfalseを返す
      }
      Serial.print("0x" + String(address, HEX) + " Address 0x");
      Serial.print(addr, HEX);
      Serial.print(": 0x");
      Serial.printf("%08X", data); // 8桁の16進数で表示
      Serial.println();
    }
  }
  return true; // 正常終了の場合はtrueを返す
}

void TWAI_initialize_settings() {
  // Initialize configuration structures using macro initializers for TWAI(CAN)
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TXD, CAN_RXD, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config =
      TWAI_FILTER_CONFIG_ACCEPT_ALL(); // Acceptance Code and Mask

  // Setting for NO reading CAN ID = 0x701
  // twai_filter_config_t f_config;
  // f_config.acceptance_code = 0x000;  // for ID to be allowed to receive
  // f_config.acceptance_mask = 0x701;  // for filtered ID
  // f_config.single_filter = true;     // Single filter

  // Installation for setting filter
  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    printf("Failed to install driver with filter\n");
    return;
  }
  printf("TWAI Driver installed\n");

  // Start TWAI driver
  if (twai_start() != ESP_OK) {
    printf("Failed to start driver\n");
    return;
  }
  printf("TWAI Driver started\n");
}

void TWAI_TXD_HeartBeat() {
  // Transmit a message
  twai_message_t message;
  message.identifier = 0x701;
  message.extd = 0;
  message.data_length_code = 1;
  message.data[0] = 5;

  /*  for (int i = 0; i < 8; i++) {
    message.data[i] = 0;
  }*/

  if (twai_transmit(&message, pdMS_TO_TICKS(1)) == ESP_OK) {
    // printf("Message queued for transmission\n");
  } else {
    // printf("Failed to queue message for transmission\n");
  }
}

void TWAI_RXD() {
  // Receive a message
  twai_message_t received_message;
  if (twai_receive(&received_message, pdMS_TO_TICKS(1)) == ESP_OK) {
    // printf("Message received\n");
    if (received_message.extd) {
      // printf("Message is in Extended Format\n");
    } else {
      // printf("Message is in Standard Format\n");
      if (received_message.identifier == 0x701) {
        return;
      } else {
        if (!(received_message.rtr)) { // Check if it's not an RTR packet
          if (received_message.identifier == 0x720) {
            return;
            /*
            //printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf0[i] = received_message.data[i];
              //printf("Data byte %d = %x\n", i, rxBuf0[i]);
              //printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
            */
          } else if (received_message.identifier == 0x1a0) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf1[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf1[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x1a1) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf2[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf2[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x1a2) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf3[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf3[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x2a0) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf4[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf4[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x2a1) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf5[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf5[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x2a2) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf6[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf6[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x3a0) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf7[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf7[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x3a1) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf8[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf8[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x3a2) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf9[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf9[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x4a0) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf10[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf10[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x4a1) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf11[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf11[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          } else if (received_message.identifier == 0x4a2) {
            // printf("ID is %x\n", received_message.identifier);
            for (int i = 0; i < received_message.data_length_code; i++) {
              rxBuf12[i] = received_message.data[i];
              // printf("Data byte %d = %x\n", i, rxBuf12[i]);
              // printf("Data byte %d = %x\n", i, received_message.data[i]);
            }
          }
        }
      }
    }
  }
}

void TWAI_Error() {
  // Reconfigure alerts to detect Error Passive and Bus-Off error states
  uint32_t alerts_to_enable = TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_OFF;
  if (twai_reconfigure_alerts(alerts_to_enable, NULL) == ESP_OK) {
    // printf("Alerts reconfigured\n");
  } else {
    printf("Failed to reconfigure alerts");
    return; // アラートの再設定に失敗した場合、関数から即座にリターンする
  }

  // アラートの待機を1秒間だけにする（あるいは非ブロックモードで確認）
  uint32_t alerts_triggered;
  if (twai_read_alerts(&alerts_triggered, pdMS_TO_TICKS(1)) == ESP_OK) {
    // アラートが発生した場合の処理をここに書く
    printf("Alert triggered: %x\n", alerts_triggered);
  }
}

void TWAI_STOP() {
  // Stop the TWAI driver
  if (twai_stop() != ESP_OK) {
    printf("Failed to stop driver\n");
    return;
  }
  printf("Driver stopped\n");
}

void TWAI_UNINSTALL() {
  // Uninstall the TWAI driver
  if (twai_driver_uninstall() != ESP_OK) {
    printf("Failed to uninstall driver\n");
    return;
  }
  printf("Driver uninstalled\n");
}

// CAN communication modules for Battery PDO
void CAN_Data_Assign() {
  Battery_SafetyStat =
      (int32_t)((((int32_t)rxBuf1[0] << 24) & 0xFF000000) |
                (((int32_t)rxBuf1[1] << 16) & 0x00FF0000) |
                (((int32_t)rxBuf1[2] << 8) & 0x0000FF00) |
                (((int32_t)rxBuf1[3] << 0) & 0x000000FF)); // SafetyStat
  Battery_PFStat =
      (int32_t)((((int32_t)rxBuf1[4] << 24) & 0xFF000000) |
                (((int32_t)rxBuf1[5] << 16) & 0x00FF0000) |
                (((int32_t)rxBuf1[6] << 8) & 0x0000FF00) |
                (((int32_t)rxBuf1[7] << 0) & 0x000000FF)); // PFStat
  Battery_SafetyAlert =
      (int32_t)((((int32_t)rxBuf2[0] << 24) & 0xFF000000) |
                (((int32_t)rxBuf2[1] << 16) & 0x00FF0000) |
                (((int32_t)rxBuf2[2] << 8) & 0x0000FF00) |
                (((int32_t)rxBuf2[3] << 0) & 0x000000FF)); // SafetyAlert
  Battery_PFAlert =
      (int32_t)((((int32_t)rxBuf2[4] << 24) & 0xFF000000) |
                (((int32_t)rxBuf2[5] << 16) & 0x00FF0000) |
                (((int32_t)rxBuf2[6] << 8) & 0x0000FF00) |
                (((int32_t)rxBuf2[7] << 0) & 0x000000FF)); // PFAlert
  // Battery_Temp = makeWord(rxBuf3[1], rxBuf3[0]); // Tdeg //0.1K // Tdeg = Tk
  // -273
  Battery_Temp = (int16_t)((rxBuf3[1] << 8) | rxBuf3[0]);
  Battery_Voltage = makeWord(rxBuf3[3], rxBuf3[2]); // mV

  Battery_Current = (~makeWord(rxBuf3[5], rxBuf3[4]) +
                     1); // mA // Discharge is positive direction // Gain = 0.5
  float Battery_Current_float =
      (float)Battery_Current; // int16_tからfloatに変換
  Battery_Current_byte = commonFunctions.floatToByte(
      Battery_Current_float, 0.0, 27500.0); // floatからbyteに変換
  Battery_Ave_Current = (~makeWord(rxBuf3[7], rxBuf3[6]) +
                         1); // mA // Charge is negative direction // Gain = 0.5
  Battery_SOC = makeWord(rxBuf4[1], rxBuf4[0]); // %
  Battery_SOH = makeWord(rxBuf4[3], rxBuf4[2]); // %
  Battery_RTC = (int32_t)((((int32_t)rxBuf4[4] << 24) & 0xFF000000) |
                          (((int32_t)rxBuf4[5] << 16) & 0x00FF0000) |
                          (((int32_t)rxBuf4[6] << 8) & 0x0000FF00) |
                          (((int32_t)rxBuf4[7] << 0) &
                           0x000000FF));               // Real Time Clock 4byte
  Battery_C4_Voltage = makeWord(rxBuf5[1], rxBuf5[0]); // mV
  Battery_C3_Voltage = makeWord(rxBuf5[3], rxBuf5[2]); // mV
  Battery_C2_Voltage = makeWord(rxBuf5[5], rxBuf5[4]); // mV
  Battery_C1_Voltage = makeWord(rxBuf5[7], rxBuf5[6]); // mV
  Battery_RunTimeEmpty = makeWord(rxBuf6[1], rxBuf6[0]);       // min
  Battery_AverageTimeToEmpty = makeWord(rxBuf6[3], rxBuf6[2]); // min
  Battery_ManufacturerDate = makeWord(rxBuf6[5], rxBuf6[4]);
  Battery_SerialNumber = makeWord(rxBuf6[7], rxBuf6[6]);
  Battery_CycleCount = makeWord(rxBuf8[1], rxBuf8[0]); // cycles

  MainStateMachine::setBattery_Current_byte(Battery_Current_byte);
  MainStateMachine::setBatterySOC(Battery_SOC);

  // Serial.print( // Note: Limited to 64byte
  //     String(Battery_SafetyStat, HEX) + ", " + String(Battery_PFStat, HEX) +
  //     ", " + String(Battery_SafetyAlert, HEX) + ", " +
  //     String(Battery_PFAlert, HEX) + ", " + String(Battery_Temp, DEC) // Tdeg
  //     + ", " + String(Battery_Voltage, DEC)                           // mV
  //     + ", " + String(Battery_Current, DEC)                           // mA
  //     + ", " + String(Battery_Ave_Current, DEC)                       // mA
  //     + ", " + String(Battery_SOC, DEC)                               // %
  //     + ", " + String(Battery_C4_Voltage, DEC)                        // mV
  //     + ", " + String(Battery_C3_Voltage, DEC)                        // mV
  //     + ", " + String(Battery_C2_Voltage, DEC)                        // mV
  //     + ", " + String(Battery_C1_Voltage, DEC)                        // mV
  //     + ", " + String(Battery_RunTimeEmpty, DEC)                      // min
  //     + ", " + String(Battery_AverageTimeToEmpty, DEC)                // min
  //     + ", " + String(Battery_CycleCount, DEC));                      //
  //     cycles
  // Serial.println();
}

// CAN communication modules for Battery PDO Serial Monitor
void CAN_Serial_Monitor() {
  /*  Serial.print(String("720h:")
      + ", " + String(rxBuf0[0],HEX)
      + ", " + String(rxBuf0[1],HEX)
      + ", " + String(rxBuf0[2],HEX)
      + ", " + String(rxBuf0[3],HEX)
      + ", " + String(rxBuf0[4],HEX)
      + ", " + String(rxBuf0[5],HEX)
      + ", " + String(rxBuf0[6],HEX)
      + ", " + String(rxBuf0[7],HEX));
  Serial.println();
*/
  Serial.print(String("1A0h:") + ", " + String(rxBuf1[0], HEX) + ", " +
               String(rxBuf1[1], HEX) + ", " + String(rxBuf1[2], HEX) + ", " +
               String(rxBuf1[3], HEX) + ", " + String(rxBuf1[4], HEX) + ", " +
               String(rxBuf1[5], HEX) + ", " + String(rxBuf1[6], HEX) + ", " +
               String(rxBuf1[7], HEX));
  Serial.println();

  Serial.print(String("1A1h:") + ", " + String(rxBuf2[0], HEX) + ", " +
               String(rxBuf2[1], HEX) + ", " + String(rxBuf2[2], HEX) + ", " +
               String(rxBuf2[3], HEX) + ", " + String(rxBuf2[4], HEX) + ", " +
               String(rxBuf2[5], HEX) + ", " + String(rxBuf2[6], HEX) + ", " +
               String(rxBuf2[7], HEX));
  Serial.println();

  Serial.print(String("1A2h:") + ", " + String(rxBuf3[0], HEX) + ", " +
               String(rxBuf3[1], HEX) + ", " + String(rxBuf3[2], HEX) + ", " +
               String(rxBuf3[3], HEX) + ", " + String(rxBuf3[4], HEX) + ", " +
               String(rxBuf3[5], HEX) + ", " + String(rxBuf3[6], HEX) + ", " +
               String(rxBuf3[7], HEX));
  Serial.println();

  Serial.print(String("2A0h:") + ", " + String(rxBuf4[0], HEX) + ", " +
               String(rxBuf4[1], HEX) + ", " + String(rxBuf4[2], HEX) + ", " +
               String(rxBuf4[3], HEX) + ", " + String(rxBuf4[4], HEX) + ", " +
               String(rxBuf4[5], HEX) + ", " + String(rxBuf4[6], HEX) + ", " +
               String(rxBuf4[7], HEX));
  Serial.println();

  Serial.print(String("2A1h:") + ", " + String(rxBuf5[0], HEX) + ", " +
               String(rxBuf5[1], HEX) + ", " + String(rxBuf5[2], HEX) + ", " +
               String(rxBuf5[3], HEX) + ", " + String(rxBuf5[4], HEX) + ", " +
               String(rxBuf5[5], HEX) + ", " + String(rxBuf5[6], HEX) + ", " +
               String(rxBuf5[7], HEX));
  Serial.println();

  Serial.print(String("2A2h:") + ", " + String(rxBuf6[0], HEX) + ", " +
               String(rxBuf6[1], HEX) + ", " + String(rxBuf6[2], HEX) + ", " +
               String(rxBuf6[3], HEX) + ", " + String(rxBuf6[4], HEX) + ", " +
               String(rxBuf6[5], HEX) + ", " + String(rxBuf6[6], HEX) + ", " +
               String(rxBuf6[7], HEX));
  Serial.println();

  Serial.print(String("3A0h:") + ", " + String(rxBuf7[0], HEX) + ", " +
               String(rxBuf7[1], HEX) + ", " + String(rxBuf7[2], HEX) + ", " +
               String(rxBuf7[3], HEX) + ", " + String(rxBuf7[4], HEX) + ", " +
               String(rxBuf7[5], HEX) + ", " + String(rxBuf7[6], HEX) + ", " +
               String(rxBuf7[7], HEX));
  Serial.println();

  Serial.print(String("3A1h:") + ", " + String(rxBuf8[0], HEX) + ", " +
               String(rxBuf8[1], HEX) + ", " + String(rxBuf8[2], HEX) + ", " +
               String(rxBuf8[3], HEX) + ", " + String(rxBuf8[4], HEX) + ", " +
               String(rxBuf8[5], HEX) + ", " + String(rxBuf8[6], HEX) + ", " +
               String(rxBuf8[7], HEX));
  Serial.println();

  Serial.print(String("3A2h:") + ", " + String(rxBuf9[0], HEX) + ", " +
               String(rxBuf9[1], HEX) + ", " + String(rxBuf9[2], HEX) + ", " +
               String(rxBuf9[3], HEX) + ", " + String(rxBuf9[4], HEX) + ", " +
               String(rxBuf9[5], HEX) + ", " + String(rxBuf9[6], HEX) + ", " +
               String(rxBuf9[7], HEX));
  Serial.println();

  Serial.print(String("4A0h:") + ", " + String(rxBuf10[0], HEX) + ", " +
               String(rxBuf10[1], HEX) + ", " + String(rxBuf10[2], HEX) + ", " +
               String(rxBuf10[3], HEX) + ", " + String(rxBuf10[4], HEX) + ", " +
               String(rxBuf10[5], HEX) + ", " + String(rxBuf10[6], HEX) + ", " +
               String(rxBuf10[7], HEX));
  Serial.println();

  Serial.print(String("4A1h:") + ", " + String(rxBuf11[0], HEX) + ", " +
               String(rxBuf11[1], HEX) + ", " + String(rxBuf11[2], HEX) + ", " +
               String(rxBuf11[3], HEX) + ", " + String(rxBuf11[4], HEX) + ", " +
               String(rxBuf11[5], HEX) + ", " + String(rxBuf11[6], HEX) + ", " +
               String(rxBuf11[7], HEX));
  Serial.println();

  Serial.print(String("4A2h:") + ", " + String(rxBuf12[0], HEX) + ", " +
               String(rxBuf12[1], HEX) + ", " + String(rxBuf12[2], HEX) + ", " +
               String(rxBuf12[3], HEX) + ", " + String(rxBuf12[4], HEX) + ", " +
               String(rxBuf12[5], HEX) + ", " + String(rxBuf12[6], HEX) + ", " +
               String(rxBuf12[7], HEX));
  Serial.println();
}

void setup() {

  MainStateMachine::initialize();

  MCT8329AstartupRoutine();
  checkAndCorrectParameters(I2C_MCT8329A_RIGHT_ADDRESS);
  MCT8329A_readEEPROM(I2C_MCT8329A_RIGHT_ADDRESS);
  checkAndCorrectParameters(I2C_MCT8329A_LEFT_ADDRESS);
  MCT8329A_readEEPROM(I2C_MCT8329A_LEFT_ADDRESS);

  TWAI_initialize_settings();

  // LEDs Indication on start
  digitalWrite(LED_3, HIGH);
  digitalWrite(LED_4, HIGH);
  delay(100);
  digitalWrite(LED_3, LOW);
  digitalWrite(LED_4, LOW);
  delay(100);

  // Watchdog timer settings
  // randomSeed(millis());
  timer = timerBegin(0, 800, true);                // timer 0, div 800
  timerAttachInterrupt(timer, &resetModule, true); // attach callback
  timerAlarmWrite(timer, TIMEOUT * 1000, false);   // set time in us
  timerAlarmEnable(timer);                         // enable interrupt
}

void loop() {

  // Watchdog timer set
  timerWrite(timer, 0); // reset timer (feed watchdog)

  TWAI_RXD();

  MainStateMachine::manageStateActions();

  // 100ms cycle task
  if (constant_Loop2 < millis()) {
    MainStateMachine::checkButtonPress();

    TWAI_TXD_HeartBeat();

    constant_Loop2 = millis() + 100;
  }

  // 500ms cycle task
  if (constant_Loop3 < millis()) {

    CAN_Data_Assign();
    // CAN_Serial_Monitor();   // only for CAN bus debug
    // TWAI_Error();

    checkAndClearFault(I2C_MCT8329A_LEFT_ADDRESS, nFAULT_ESC_L);
    checkAndClearFault(I2C_MCT8329A_RIGHT_ADDRESS, nFAULT_ESC_R);

    printMotorSpeedAndBusCurrent(I2C_MCT8329A_RIGHT_ADDRESS);
    motorSpeed8bit_R = motorSpeed8bit;

    printMotorSpeedAndBusCurrent(I2C_MCT8329A_LEFT_ADDRESS);
    motorSpeed8bit_L = motorSpeed8bit;

    Get_Thermistor_Value();
    ChipHardware::getDCCurrentValues();

    MainStateMachine::setMotorSpeed8bit_L(motorSpeed8bit_L);
    MainStateMachine::setMotorSpeed8bit_R(motorSpeed8bit_R);

    constant_Loop3 = millis() + 500;
  }

  // 1sec cycle task
  if (constant_Loop4 < millis()) {
    MainStateMachine::checkDroneBattery();

    digitalWrite(LED_3, !digitalRead(LED_3));

    constant_Loop4 = millis() + 1000;
  }
}
