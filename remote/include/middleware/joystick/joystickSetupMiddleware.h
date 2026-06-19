#ifndef JOYSTICK_SETUP_MIDDLEWARE_H
#define JOYSTICK_SETUP_MIDDLEWARE_H

#include <Arduino.h>

struct RemoteData {
  uint16_t stick_x;
  uint16_t stick_y;
  uint8_t stick_p;

  RemoteData() = default;

  RemoteData(uint16_t x, uint16_t y, uint8_t p)
      : stick_x(x), stick_y(y), stick_p(p) {}
};

class JoystickSetupMiddleware {
public:
  static void initializeJoystick();
  static RemoteData getJoystickInformation();
  static void printCurrentValues();

private:
  static int stick_center_offset_x;
  static int stick_center_offset_y;
};

#endif // JOYSTICK_SETUP_MIDDLEWARE_H