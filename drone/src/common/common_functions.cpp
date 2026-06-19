#include "drone/include/common/common_functions.h"

byte CommonFunctions::floatToByte(float value, float minValue, float maxValue) {
  return (byte)constrain((value - minValue) * 255.0 / (maxValue - minValue), 0,
                         255);
}

// This algorithm is derived from the Quake III fast inverse sqrt algorithm, and
// uses the sqrt identity to calculate sqrt
float CommonFunctions::fastSqrt(float number) {
  // Make float and int variables occupying the same memory space
  union {
    float x_0;
    int integerRepresentation;
  };

  x_0 = number;
  const int K_correction = 0x5f3759df;
  integerRepresentation = K_correction - (integerRepresentation >> 1);
  float x_1 = x_0 * (1.5f - (number * 0.5) * (x_0 * x_0));

  return x_1 * number;
}

float CommonFunctions::fastAtan2(float y, float x) {
  const float ONEQTR_PI = M_PI / 4.0;
  const float THRQTR_PI = 3.0 * M_PI / 4.0;
  float r, angle;
  float abs_y = fabs(y) + 1e-10f; // kludge to prevent 0/0 condition
  if (x < 0.0f) {
    r = (x + abs_y) / (abs_y - x);
    angle = THRQTR_PI;
  }
  // When x or y is equal to floating point 0, return 0.0
  else if (fabs(x) < 1e-10f && fabs(y) < 1e-10f) {
    return 0.0f;
  } else {
    r = (x - abs_y) / (x + abs_y);
    angle = ONEQTR_PI;
  }
  angle += (0.1963f * r * r - 0.9817f) * r;
  if (y < 0.0f)
    return (-angle); // negate if in quad III or IV
  else
    return (angle);
}