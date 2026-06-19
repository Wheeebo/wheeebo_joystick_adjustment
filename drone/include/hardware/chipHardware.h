#ifndef CHIP_HARDWARE_H
#define CHIP_HARDWARE_H

class ChipHardware {
public:
  static void initializeChip();
  static void getDCCurrentValues();

private:
  static void calculateOffset();
  static float getDCCurrentValue(int channel);
};

#endif // CHIP_HARDWARE_H
