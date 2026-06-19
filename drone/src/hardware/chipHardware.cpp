#include "drone/include/hardware/chipHardware.h"
#include "drone/include/application/mainStateMachine.h"
#include "drone/include/common/common_functions.h"
#include "drone/include/constants.h"

#include <Arduino.h>

float offset_INA_1 = 0.0;
float offset_INA_2 = 0.0;

void ChipHardware::initializeChip() {
  // ESP32 Chip Information Display
  uint64_t chipid;
  chipid = ESP.getEfuseMac(); // The chip ID is essentially its MAC
                              // address(length: 6 bytes).
  esp_chip_info_t chip_info;
  esp_chip_info(&chip_info);

  calculateOffset(); // 起動時にINAのオフセットを計算
}

void ChipHardware::calculateOffset() {
  offset_INA_1 = getDCCurrentValue(INA_1);
  offset_INA_2 = getDCCurrentValue(INA_2);
}

float ChipHardware::getDCCurrentValue(int channel) {
  const int numReadings = 1; // 平均化のための読み取り回数
  int readings[numReadings]; // 読み取り値を保存する配列
  int total = 0;             // 読み取り値の合計
  int average = 0;           // 読み取り値の平均

  for (int i = 0; i < numReadings; i++) {
    readings[i] = analogRead(channel);
    total += readings[i];
    // delay(1);
  }
  average = total / numReadings;

  float dc_current_value = 0.0186 * average - 33;

  // オフセット補正
  if (channel == INA_1) {
    dc_current_value -= offset_INA_1;
  } else if (channel == INA_2) {
    dc_current_value -= offset_INA_2;
  }

  return dc_current_value;
}

void ChipHardware::getDCCurrentValues() {
  float current_INA_1 = getDCCurrentValue(INA_1);
  float current_INA_2 = getDCCurrentValue(INA_2);

  const float min_current_Value = -50.0;
  const float max_current_Value = 50.0;

  // 電流値を8ビットのデータに変換
  byte current_INA_1_byte = CommonFunctions::floatToByte(
      current_INA_1, min_current_Value, max_current_Value);
  byte current_INA_2_byte = CommonFunctions::floatToByte(
      current_INA_2, min_current_Value, max_current_Value);

  MainStateMachine::setCurrent_INA_1_byte(current_INA_1_byte);
  MainStateMachine::setCurrent_INA_2_byte(current_INA_2_byte);
}
