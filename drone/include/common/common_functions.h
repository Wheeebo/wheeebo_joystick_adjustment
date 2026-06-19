#ifndef COMMON_FUNCTIONS_H
#define COMMON_FUNCTIONS_H

#include <Arduino.h>

class CommonFunctions {
public:
    static byte floatToByte(float value, float minValue, float maxValue);
    static float fastSqrt(float x);
    static float fastAtan2(float y, float x);
};

#endif // COMMON_FUNCTIONS_H