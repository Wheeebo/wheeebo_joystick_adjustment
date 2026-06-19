#ifndef JOYSTICK_CONTROL_H
#define JOYSTICK_CONTROL_H

#include <Arduino.h>

// Dynamic joystick range scaler to handle hardware drift in remotes.
// Starts with conservative initial max/min values and dynamically updates
// as higher/lower values are observed. This allows degraded remotes to reach
// full speed while normal remotes gradually learn their full range.
class JoystickRangeScaler {
public:
  // Reset to initial conservative values (call when new remote connects)
  static void reset();

  // Scale a single axis value using dynamic max tracking
  static uint8_t scaleStickY(uint8_t rawY);
  static uint8_t scaleStickX(uint8_t rawX);

private:
  static const uint8_t CENTER = 128;
  static const uint8_t INITIAL_FWD_MAX = 206;  // Conservative initial max
  static const uint8_t INITIAL_BWD_MIN = 15;   // Conservative initial min

  // Tracked max/min values (updated dynamically)
  static uint8_t fwdMaxY, bwdMinY;
  static uint8_t fwdMaxX, bwdMinX;
};

class JoystickMapping {
private:
  const float momentGain = 0.75;

public:
  std::pair<int, float> convertToPolar(int &x, int &y);
  float roundToSnapAngle(float &theta);
  int smoothInput(int &currentValue, int &previousValue,
                  float &smoothingFactor);
  std::pair<int, int> convertJoystickToMotorValues(int radius, float theta);
  static std::pair<int, int> joystickToMotorConversion(float joystickX,
                                                       float joystickY,
                                                       int &motorRightPrevious,
                                                       int &motorLeftPrevious);

private:
  static std::pair<int, float> checkBrakeCondition(float theta, int radius);
};

#endif // JOYSTICK_CONTROL_H
