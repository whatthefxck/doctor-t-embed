#include "battery.h"
#include <Arduino.h>
#include <Wire.h>

#define BQ27220_ADDR 0x55
#define BQ27220_SOC 0x2C

static int readGaugeReg(uint8_t reg) {
    Wire.beginTransmission(BQ27220_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return -1;
    if (Wire.requestFrom(BQ27220_ADDR, 2) < 2) return -1;
    uint16_t lo = Wire.read();
    uint16_t hi = Wire.read();
    return (int)(lo | (hi << 8));
}

void batteryInit() {
    Wire.begin(GROVE_SDA, SYS_I2C_SCL);
}

int batteryPercent() {
    int pct = readGaugeReg(BQ27220_SOC);
    if (pct < 0) return -1;
    if (pct > 100) pct = 100;
    return pct;
}
