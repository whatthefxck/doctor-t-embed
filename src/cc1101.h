#pragma once
#include <Arduino.h>
#include <SPI.h>

void cc1101_begin(SPIClass *spi);

uint8_t cc1101_strobe(uint8_t strobe);
uint8_t cc1101_write_reg(uint8_t reg, uint8_t data);
uint8_t cc1101_read_reg(uint8_t reg);
void cc1101_set_pa_table(const uint8_t data[8]);
bool cc1101_wait_status_state(uint8_t state, uint32_t timeout_us);
uint8_t cc1101_get_version();
uint32_t cc1101_set_frequency(uint32_t hz);

void cc1101_reset();
bool cc1101_present();
void cc1101_load_preset(const uint8_t *preset_data);
void cc1101_flush_rx();
void cc1101_rx();
void cc1101_idle();
