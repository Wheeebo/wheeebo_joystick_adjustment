#ifndef PowerHardware_H
#define PowerHardware_H

class PowerHardware {
public:
  static void enterDeepSleep();
  static void setBatterySOC();
  static int getRemoteBatterySOC();
  static bool remoteShouldRecharge();
};

#endif // PowerHardware_H
