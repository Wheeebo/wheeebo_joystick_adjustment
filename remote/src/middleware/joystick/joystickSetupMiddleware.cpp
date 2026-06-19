#include "remote/include/middleware/joystick/joystickSetupMiddleware.h"
#include "remote/include/constants.h"
#include <Arduino.h>

int JoystickSetupMiddleware::stick_center_offset_x = 0;
int JoystickSetupMiddleware::stick_center_offset_y = 0;

void JoystickSetupMiddleware::initializeJoystick() {
  // Obtaining correction values to calculate the center of the stick
  stick_center_offset_x =
      128 -
      analogRead(STICK_X) / 16; // Stick Neutral ADC Value = 2048 / 16 = 128
  stick_center_offset_y =
      128 -
      analogRead(STICK_Y) / 16; // Stick Neutral ADC Value = 2048 / 16 = 128

  Serial.println("=== Joystick Diagnostic Tool ===");
  Serial.printf("Startup offset X=%d, Y=%d | Limit=%.1f | Deadzone=+-%d\n",
                stick_center_offset_x, stick_center_offset_y,
                (float)STICK_VALUE_MOVE2, JOY_CENTER_MARGIN);

  if ((stick_center_offset_x > (STICK_VALUE_MOVE2)) ||
      (stick_center_offset_x < (-1 * STICK_VALUE_MOVE2)) ||
      (stick_center_offset_y > (STICK_VALUE_MOVE2)) ||
      (stick_center_offset_y < (-1 * STICK_VALUE_MOVE2))) {
    // In diagnostic mode: print warning but do NOT go to deep sleep
    Serial.println("!!! StickCenter_offset_ERROR - continuing in diagnostic mode !!!");
    Serial.println("Joystick center is out of range. Adjust deadzone or recenter joystick.");
  }

  Serial.println("--- Live joystick values will follow (format: rawX /16 offset finalX[DZ?]) ---");
}

void JoystickSetupMiddleware::printCurrentValues() {
  int rawX = analogRead(STICK_X);
  int rawY = analogRead(STICK_Y);
  int x16  = rawX / 16;
  int y16  = rawY / 16;
  int finalX = x16 + stick_center_offset_x;
  int finalY = y16 + stick_center_offset_y;

  if (finalX > 255) finalX = 255;
  else if (finalX < 0) finalX = 0;
  if (finalY > 255) finalY = 255;
  else if (finalY < 0) finalY = 0;

  bool deadX = (finalX < 128 + JOY_CENTER_MARGIN && finalX > 128 - JOY_CENTER_MARGIN);
  bool deadY = (finalY < 128 + JOY_CENTER_MARGIN && finalY > 128 - JOY_CENTER_MARGIN);

  Serial.printf("X: raw=%4d /16=%3d offs=%3d -> %3d%s  |  Y: raw=%4d /16=%3d offs=%3d -> %3d%s\n",
                rawX, x16, stick_center_offset_x, finalX, deadX ? "[DZ]" : "    ",
                rawY, y16, stick_center_offset_y, finalY, deadY ? "[DZ]" : "    ");
}

RemoteData JoystickSetupMiddleware::getJoystickInformation() {
  // Obtains information about the value required for transmission
  uint16_t stick_x = analogRead(STICK_X) / 16; // + stick_center_offset_x;
  uint16_t stick_y = analogRead(STICK_Y) / 16; // + stick_center_offset_y;
  uint8_t stick_p = !digitalRead(STICK_P);

  // Correction of stick center (changed to make the median 128)
  stick_x = stick_x + stick_center_offset_x;
  stick_y = stick_y + stick_center_offset_y;

  // Processing when a connection is established
  if (stick_x > 255) {
    stick_x = 255;
  } else if (stick_x < 0) {
    stick_x = 0;
  }
  if (stick_y > 255) {
    stick_y = 255;
  } else if (stick_y < 0) {
    stick_y = 0;
  }

  // JoyStick dead-zone
  if (stick_x < 128 + JOY_CENTER_MARGIN && stick_x > 128 - JOY_CENTER_MARGIN) {
    stick_x = 128;
  }
  if (stick_y < 128 + JOY_CENTER_MARGIN && stick_y > 128 - JOY_CENTER_MARGIN) {
    stick_y = 128;
  }

  RemoteData remoteData(stick_x, stick_y, stick_p);

  return remoteData;
}