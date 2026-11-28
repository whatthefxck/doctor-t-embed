#pragma once
#include "vehicles_common.h"
#include <Arduino.h>

class Protocol;
Protocol *Ford_V1_Protocol();

#define FORD_V1_NAME "Ford V1"
#define FORD_V1_DATA_BYTES 17

class FordV1 {
public:
    FordV1() { reset(); }

    void reset();
    void feed(bool level, uint32_t duration);
    void setComplete(void (*fn)(void *), void *ctx) {
        _oncomplete = fn;
        _ocx = ctx;
    }

    uint64_t key1 = 0;
    uint64_t key2 = 0;
    uint16_t crc_calc = 0;
    uint32_t serial = 0;
    uint8_t btn = 0;
    uint32_t cnt = 0;
    bool encryptionSupported = false;
    uint8_t raw_bytes[FORD_V1_DATA_BYTES + 1] = {0};
    uint8_t plain9[9] = {0};

    String getString() const;
    String toBruce(uint32_t frequency) const;

    void applyFields(uint32_t serial, uint8_t btn, uint32_t cnt);
    std::vector<PulseStep> buildUpload(uint32_t serial, uint8_t btn, uint32_t cnt);
    bool recomputeFromKeys();

    static bool fromBruce(const String &data, FordV1 &out, uint32_t &frequency);

private:
    uint32_t _parser_step = 0;
    uint32_t _decode_data = 0;
    uint32_t _decode_count_bit = 0;
    uint8_t _byte_count = 0;
    ManchesterState _manchester = ManchesterStateMid1;
    uint16_t _preamble_count = 0;
    uint8_t _sync_event_idx = 0;
    uint8_t _sync_event_count = 0;
    uint8_t _sync_events[8] = {0};
    void (*_oncomplete)(void *) = nullptr;
    void *_ocx = nullptr;

    bool processData();
    bool tryLastByteVariants();
};
