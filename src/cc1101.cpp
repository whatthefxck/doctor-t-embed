#include "cc1101.h"
#include <string.h>

#define CC1101_QUARTZ 26000000UL
#define CC1101_FDIV 0x10000UL
#define CC1101_READ 0x80
#define CC1101_BURST 0x40

#define CC1101_IOCFG0 0x02
#define CC1101_FREQ2 0x0D
#define CC1101_FREQ1 0x0E
#define CC1101_FREQ0 0x0F
#define CC1101_PATABLE 0x3E
#define CC1101_STATUS_VERSION 0x31

#define CC1101_STROBE_SRES 0x30
#define CC1101_STROBE_SRX 0x34
#define CC1101_STROBE_SIDLE 0x36
#define CC1101_STROBE_SFRX 0x3A
#define CC1101_STROBE_SNOP 0x3D

#define CC1101_IOCFG_HIGH_Z 0x2E
#define CC1101_STATE_IDLE 0
#define CC1101_STATE_RX 1

static SPIClass *s_spi = nullptr;
static SPISettings s_set(4000000, MSBFIRST, SPI_MODE0);

static inline void csHigh() { digitalWrite(CC1101_SS_PIN, HIGH); }

static inline void csSelect() {
    digitalWrite(CC1101_SS_PIN, LOW);
    uint32_t t0 = micros();
    while (digitalRead(CC1101_MISO_PIN) && (micros() - t0) < 2000) {
    }
}

void cc1101_begin(SPIClass *spi) {
    s_spi = spi;
    pinMode(CC1101_SS_PIN, OUTPUT);
    csHigh();
}

uint8_t cc1101_strobe(uint8_t strobe) {
    s_spi->beginTransaction(s_set);
    csSelect();
    uint8_t status = s_spi->transfer(strobe);
    csHigh();
    s_spi->endTransaction();
    return status;
}

uint8_t cc1101_write_reg(uint8_t reg, uint8_t data) {
    s_spi->beginTransaction(s_set);
    csSelect();
    s_spi->transfer(reg);
    uint8_t status = s_spi->transfer(data);
    csHigh();
    s_spi->endTransaction();
    return status;
}

uint8_t cc1101_read_reg(uint8_t reg) {
    s_spi->beginTransaction(s_set);
    csSelect();
    s_spi->transfer(reg | CC1101_READ);
    uint8_t data = s_spi->transfer(0x00);
    csHigh();
    s_spi->endTransaction();
    return data;
}

void cc1101_set_pa_table(const uint8_t data[8]) {
    s_spi->beginTransaction(s_set);
    csSelect();
    s_spi->transfer(CC1101_PATABLE | CC1101_BURST);
    for (uint8_t i = 0; i < 8; i++) s_spi->transfer(data[i]);
    csHigh();
    s_spi->endTransaction();
}

bool cc1101_wait_status_state(uint8_t state, uint32_t timeout_us) {
    uint32_t t0 = micros();
    while (micros() - t0 < timeout_us) {
        uint8_t st = cc1101_strobe(CC1101_STROBE_SNOP);
        if (((st >> 4) & 0x07) == state) return true;
    }
    return false;
}

uint8_t cc1101_get_version() {
    return cc1101_read_reg(CC1101_STATUS_VERSION | CC1101_BURST);
}

uint32_t cc1101_set_frequency(uint32_t hz) {
    uint64_t real_value = (uint64_t)hz * CC1101_FDIV / CC1101_QUARTZ;
    cc1101_write_reg(CC1101_FREQ2, (real_value >> 16) & 0xFF);
    cc1101_write_reg(CC1101_FREQ1, (real_value >> 8) & 0xFF);
    cc1101_write_reg(CC1101_FREQ0, (real_value >> 0) & 0xFF);
    return (uint32_t)(real_value * CC1101_QUARTZ / CC1101_FDIV);
}

void cc1101_reset() {
    pinMode(CC1101_GDO0_PIN, INPUT);
    cc1101_strobe(CC1101_STROBE_SIDLE);
    cc1101_strobe(CC1101_STROBE_SRES);
    cc1101_write_reg(CC1101_IOCFG0, CC1101_IOCFG_HIGH_Z);
}

bool cc1101_present() {
    uint8_t v = cc1101_get_version();
    return (v != 0x00 && v != 0xFF);
}

void cc1101_load_preset(const uint8_t *preset_data) {
    cc1101_reset();
    uint32_t i = 0;
    uint8_t pa[8] = {0};
    while (preset_data[i]) {
        if ((preset_data[i] & 0xC0) == 0)
            cc1101_write_reg(preset_data[i], preset_data[i + 1]);
        i += 2;
    }
    memcpy(pa, &preset_data[i + 2], 8);
    cc1101_set_pa_table(pa);
}

void cc1101_flush_rx() {
    cc1101_strobe(CC1101_STROBE_SFRX);
}

void cc1101_rx() {
    cc1101_strobe(CC1101_STROBE_SRX);
    cc1101_wait_status_state(CC1101_STATE_RX, 10000);
}

void cc1101_idle() {
    cc1101_strobe(CC1101_STROBE_SIDLE);
    cc1101_wait_status_state(CC1101_STATE_IDLE, 10000);
}
