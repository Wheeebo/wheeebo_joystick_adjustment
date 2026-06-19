#include "drone/include/hardware/i2cHardware.h"
#include "drone/include/constants.h"
#include <Wire.h>

void I2CHardware::initializeI2C() {
  // I2C Initialize
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
}