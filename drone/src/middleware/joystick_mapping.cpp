#include "drone/include/middleware/joystick_mapping.h"
#include "drone/include/common/common_functions.h"
#include "drone/include/hardware/motor_hardware.h"
#include <Arduino.h>

#ifndef NUM_ANGLES
#define NUM_ANGLES 48
#endif

#ifndef JOYSTICK_MID
#define JOYSTICK_MID 128
#endif

// JoystickRangeScaler static member initialization
uint8_t JoystickRangeScaler::fwdMaxY = JoystickRangeScaler::INITIAL_FWD_MAX;
uint8_t JoystickRangeScaler::bwdMinY = JoystickRangeScaler::INITIAL_BWD_MIN;
uint8_t JoystickRangeScaler::fwdMaxX = JoystickRangeScaler::INITIAL_FWD_MAX;
uint8_t JoystickRangeScaler::bwdMinX = JoystickRangeScaler::INITIAL_BWD_MIN;

void JoystickRangeScaler::reset() {
  fwdMaxY = INITIAL_FWD_MAX;
  bwdMinY = INITIAL_BWD_MIN;
  fwdMaxX = INITIAL_FWD_MAX;
  bwdMinX = INITIAL_BWD_MIN;
}

uint8_t JoystickRangeScaler::scaleStickY(uint8_t rawY) {
  if (rawY > CENTER) {
    // Forward direction: update max if new value is higher
    if (rawY > fwdMaxY && rawY <= 255) {
      fwdMaxY = rawY;
    }
    // Prevent division by zero
    if (fwdMaxY <= CENTER) {
      fwdMaxY = CENTER + 1;
    }
    // Scale: [CENTER, fwdMaxY] -> [CENTER, 255]
    float t = (float)(rawY - CENTER) / (float)(fwdMaxY - CENTER);
    int16_t scaled = (int16_t)(CENTER + t * 127.0f + 0.5f);
    return (scaled > 255) ? 255 : (uint8_t)scaled;
  } else if (rawY < CENTER) {
    // Backward direction: update min if new value is lower
    if (rawY < bwdMinY && rawY >= 0) {
      bwdMinY = rawY;
    }
    // Prevent division by zero
    if (bwdMinY >= CENTER) {
      bwdMinY = CENTER - 1;
    }
    // Scale: [bwdMinY, CENTER] -> [0, CENTER]
    float t = (float)(CENTER - rawY) / (float)(CENTER - bwdMinY);
    int16_t scaled = (int16_t)(CENTER - t * 128.0f + 0.5f);
    return (scaled < 0) ? 0 : (uint8_t)scaled;
  }
  return CENTER;
}

uint8_t JoystickRangeScaler::scaleStickX(uint8_t rawX) {
  if (rawX > CENTER) {
    // Right direction: update max if new value is higher
    if (rawX > fwdMaxX && rawX <= 255) {
      fwdMaxX = rawX;
    }
    // Prevent division by zero
    if (fwdMaxX <= CENTER) {
      fwdMaxX = CENTER + 1;
    }
    // Scale: [CENTER, fwdMaxX] -> [CENTER, 255]
    float t = (float)(rawX - CENTER) / (float)(fwdMaxX - CENTER);
    int16_t scaled = (int16_t)(CENTER + t * 127.0f + 0.5f);
    return (scaled > 255) ? 255 : (uint8_t)scaled;
  } else if (rawX < CENTER) {
    // Left direction: update min if new value is lower
    if (rawX < bwdMinX && rawX >= 0) {
      bwdMinX = rawX;
    }
    // Prevent division by zero
    if (bwdMinX >= CENTER) {
      bwdMinX = CENTER - 1;
    }
    // Scale: [bwdMinX, CENTER] -> [0, CENTER]
    float t = (float)(CENTER - rawX) / (float)(CENTER - bwdMinX);
    int16_t scaled = (int16_t)(CENTER - t * 128.0f + 0.5f);
    return (scaled < 0) ? 0 : (uint8_t)scaled;
  }
  return CENTER;
}

float directlyUp = M_PI / 2;
float directlyDown = -M_PI / 2;
float directlyRight = 0;
float directlyLeft = -M_PI;
float upRight = M_PI / 4;
float upLeft = 3 * M_PI / 4;
float downRight = -M_PI / 4 + 0.0001;
float downLeft = -3 * M_PI / 4;

float thetaPrevious = 0;

// ブレーキタイマー関連の変数
static unsigned long joystickBrakeStartTime = 0;

bool joystickBrakeApplied = false;

std::pair<int, float> JoystickMapping::convertToPolar(int &x, int &y) {
  int radius = CommonFunctions::fastSqrt(x * x + y * y);
  float theta = CommonFunctions::fastAtan2(y, x);
  return std::make_pair(radius, theta);
}

float JoystickMapping::roundToSnapAngle(float &theta) {
  const int snapAngles = NUM_ANGLES;
  const float angleStep = 2 * M_PI / snapAngles;

  theta = std::fmod(theta, 2 * M_PI);
  if (theta < 0) {
    theta += 2 * M_PI;
  }

  // Calculate the index of the nearest snap angle
  int index = static_cast<int>(theta / angleStep + 0.5);

  // Calculate the rounded theta
  float roundedTheta = index * angleStep;

  // Adjust the range from [0, 2π] to [-π, π]
  if (roundedTheta > M_PI + std::numeric_limits<float>::epsilon()) {
    roundedTheta -= 2 * M_PI;
  }

  return roundedTheta;
}

bool isJoystickInTopRight(float theta) {

  return theta >= 0 && theta < directlyUp;
}

bool isJoystickInTopLeft(float theta) { return theta >= directlyUp; }

bool isJoystickInBottomLeftAndCloseToLeft(float theta) {

  return theta >= directlyLeft && theta < downLeft;
}

bool isJoystickInBottomLeftAndCloseToBottom(float theta) {
  return theta >= downLeft && theta < directlyDown;
}

bool isJoystickInBottomRightAndCloseToBottom(float theta) {

  return theta >= directlyDown && theta <= downRight;
}

bool isJoystickInBottomRightAndCloseToRight(float theta) {

  return theta > downRight && theta < directlyRight;
}

std::pair<int, int> JoystickMapping::convertJoystickToMotorValues(int radius,
                                                                  float theta) {

  int motorRightRaw, motorLeftRaw;

  // Radius >= 20 is a deadzone for the robot to not move when the joystick is
  // slightly moved from the center
  int joystickDeadZone = 20;

  // Steepness setting for the sine function. The higher the value, the faster
  // the robot will turn. The lower the value, the straighter the drone will go
  // Set value to be between 4 and 6.
  // 6 is for pros, very responsive
  // 4 is for beginners, slower response
  float sineSteepness = 6;

  // Joystick is in the first quadrant, so the robot should move forward and
  // turn to the right
  if (isJoystickInTopRight(theta)) {

    motorRightRaw = std::round(
        (radius >= joystickDeadZone) * momentGain * radius *
        std::pow((std::abs(std::sin(theta))), sineSteepness)); // 右モータ

    motorLeftRaw = std::round((radius >= joystickDeadZone) * momentGain *
                              radius); // 右モータ

  }
  // Joystick is in the second quadrant, so the robot should move forward and
  // turn to the left
  else if (isJoystickInTopLeft(theta)) {

    motorRightRaw = std::round((radius >= joystickDeadZone) * momentGain *
                               radius); // 右モータ
    motorLeftRaw = std::round(
        (radius >= joystickDeadZone) * momentGain * radius *
        std::pow((std::abs(std::sin(theta))), sineSteepness)); // 右モータ

  } else if (isJoystickInBottomLeftAndCloseToLeft(theta)) {

    motorRightRaw = std::round((radius >= joystickDeadZone) * momentGain *
                               radius); // 右モータ
    motorLeftRaw = 0;

  }
  // Joystick is in the third quadrant, so the robot should move backward and
  // turn to the left
  else if (isJoystickInBottomLeftAndCloseToBottom(theta)) {

    motorRightRaw = -std::round((radius >= joystickDeadZone) * momentGain *
                                radius); // 右モータ
    motorLeftRaw = -std::round(
        (radius >= joystickDeadZone) * momentGain * radius *
        std::pow((std::abs(std::sin(theta))), sineSteepness)); // 右モータ

  }
  // Joystick is in the fourth quadrant, so the robot should move backward and
  // turn to the right
  else if (isJoystickInBottomRightAndCloseToBottom(theta)) {

    motorRightRaw = -std::round(
        (radius >= joystickDeadZone) * momentGain * radius *
        std::pow((std::abs(std::sin(theta))), sineSteepness)); // 右モータ

    motorLeftRaw = -std::round((radius >= joystickDeadZone) * momentGain *
                               radius); // 右モータ

  } else if (isJoystickInBottomRightAndCloseToRight(theta)) {

    motorRightRaw = 0;
    motorLeftRaw = std::round((radius >= joystickDeadZone) * momentGain *
                              radius); // 右モータ

  } else {
    motorRightRaw = 0;
    motorLeftRaw = 0;
  }

  return std::make_pair(motorLeftRaw, motorRightRaw);
}

#define RATE_OF_CHANGE_BUFFER_SIZE 2
int rateOfChangeBuffer[RATE_OF_CHANGE_BUFFER_SIZE];
int bufferIndex = 0;

// Function to update the rate of change buffer and calculate the average
float updateRateOfChangeAndCalculateAverage(int currentRateOfChange) {
  // Update the buffer with the current rate of change
  rateOfChangeBuffer[bufferIndex] = currentRateOfChange;
  bufferIndex = (bufferIndex + 1) % RATE_OF_CHANGE_BUFFER_SIZE;

  // Calculate and return the average rate of change
  int sum = 0;
  for (int i = 0; i < RATE_OF_CHANGE_BUFFER_SIZE; i++) {
    sum += rateOfChangeBuffer[i];
  }
  return (float)sum / RATE_OF_CHANGE_BUFFER_SIZE;
}

// 平滑化関数（移動平均）
int JoystickMapping::smoothInput(int &currentValue, int &previousValue,
                                 float &smoothingFactor) {

  // int rateOfChange = abs(currentValue - previousValue);
  int rateOfChange =
      updateRateOfChangeAndCalculateAverage(abs(currentValue - previousValue));

  float newSmoothingFactor = smoothingFactor;

  const int rateOfChangeLowerThreshold = 10;
  const int rateOfChangeUpperThreshold = 20;

  if (rateOfChange < rateOfChangeLowerThreshold) {
    newSmoothingFactor = constrain(smoothingFactor - 0.2, 0, 1);
  } else if (rateOfChange > rateOfChangeUpperThreshold) {
    newSmoothingFactor = constrain(smoothingFactor + 0.2, 0, 1);
  } else {
    newSmoothingFactor = constrain(smoothingFactor, 0, 1);
  }

  return previousValue * newSmoothingFactor +
         currentValue * (1 - newSmoothingFactor);
}

std::pair<int, float> JoystickMapping::checkBrakeCondition(float theta,
                                                           int radius) {

  if (abs(theta) - abs(thetaPrevious) > M_PI / 4) {
    radius = 0;
    joystickBrakeApplied = true;
    joystickBrakeStartTime = millis();
    MotorHardware::activateBrakes();
    Serial.println("Joystick Braking");
  }

  if ((theta >= downLeft && theta < directlyDown && thetaPrevious < downLeft &&
       thetaPrevious >= directlyLeft) ||
      (theta < downLeft && theta >= directlyLeft && thetaPrevious >= downLeft &&
       thetaPrevious < directlyDown) ||
      (theta > downRight && theta <= directlyRight &&
       thetaPrevious <= downRight && thetaPrevious > directlyDown) ||
      (theta <= downRight && theta > directlyDown &&
       thetaPrevious > downRight && thetaPrevious <= directlyRight)) {
    radius = 0;
    joystickBrakeApplied = true;
    joystickBrakeStartTime = millis();
    MotorHardware::activateBrakes();
    Serial.println("Joystick Braking");
  }

  // ブレーキがかかっていて、XXXms経過したかチェック
  if (joystickBrakeApplied && millis() - joystickBrakeStartTime >= 350) {
    joystickBrakeApplied = false;
    MotorHardware::deactivateBrakes();
  } else if (millis() - joystickBrakeStartTime < 350) {
    radius = 0;
  }

  thetaPrevious = theta;

  return std::pair<int, float>{radius, theta};
}

std::pair<int, int>
JoystickMapping::joystickToMotorConversion(float joystickX, float joystickY,
                                           int &motorRightPrevious,
                                           int &motorLeftPrevious) {
  JoystickMapping joystickMapping;

  // Calculation of Movement Value of the RL Slusters
  int joystickXCentered = joystickX - JOYSTICK_MID;
  int joystickYCentered = joystickY - JOYSTICK_MID;

  auto [radius, theta] =
      joystickMapping.convertToPolar(joystickYCentered, joystickXCentered);

  auto [newRadius, newTheta] = checkBrakeCondition(theta, radius);

  radius = newRadius;
  theta = newTheta;

  float thetaSnap = joystickMapping.roundToSnapAngle(theta);

  auto [motorLeftRaw, motorRightRaw] =
      joystickMapping.convertJoystickToMotorValues(radius, thetaSnap);

  // motorLeft is a CCW motor so we need a -1 multiple in front since
  // negative rpm indicates forward motion instead.
  motorLeftRaw = motorLeftRaw * -1;

  // 平滑化適用 　反応が早い（0.1～0.3）　反応が遅い（0.7～0.9）
  float smoothingFactor = 0.7;

  int motorRightSmooth = joystickMapping.smoothInput(
      motorRightRaw, motorRightPrevious, smoothingFactor);
  int motorLeftSmooth = joystickMapping.smoothInput(
      motorLeftRaw, motorLeftPrevious, smoothingFactor);

  return std::make_pair(motorRightSmooth, motorLeftSmooth);
}
