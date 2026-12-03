// The I2C bus of the IMU, VL53L0X and PCA9685 modules. Used from the micro-ROS loop only, so
// no locking. Pins and clock: XPI_PIN_SDA / XPI_PIN_SCL / XPI_I2C_HZ (include/config.h).
#include <Wire.h>

#include "xpi_mcu.h"

namespace xpi {

static bool g_i2c_started = false;

bool i2c_begin() {
    if (g_i2c_started) return true;
#if defined(ARDUINO_ARCH_RP2040)
    // GP20 / GP21 are I2C0 pins (Wire); other pairs need Wire1 and its pins
    Wire.setSDA(XPI_PIN_SDA);
    Wire.setSCL(XPI_PIN_SCL);
    Wire.begin();
#else
    Wire.begin(XPI_PIN_SDA, XPI_PIN_SCL);
#endif
    Wire.setClock(XPI_I2C_HZ);
    // a missing or hung device must not stall the loop for a second
#if defined(ARDUINO_ARCH_RP2040)
    Wire.setTimeout(20, true);
#else
    Wire.setTimeOut(20);
#endif
    g_i2c_started = true;
    return true;
}

bool i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if ((size_t)Wire.requestFrom((int)addr, (int)n) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
    return true;
}

bool i2c_present(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

}  // namespace xpi
