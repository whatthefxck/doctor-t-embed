#pragma once
#include <Arduino.h>
#include <SPI.h>

bool radioInit(SPIClass *spi);
bool radioPresent();

bool rxStart(float freqMHz, const uint8_t *preset);
void rxStop();

bool rxPopFrame(char *out, size_t n);
uint32_t rxFrameCount();
