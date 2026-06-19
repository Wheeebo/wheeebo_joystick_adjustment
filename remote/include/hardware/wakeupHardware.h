#ifndef WAKEUP_MANAGEMENT_H
#define WAKEUP_MANAGEMENT_H

#include <functional>

class WakeupHardware {
public:
  static void checkWakeupCause(const std::function<void()> &callback);
};

#endif // WAKEUP_MANAGEMENT_H
