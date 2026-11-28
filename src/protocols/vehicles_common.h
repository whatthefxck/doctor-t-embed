#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <vector>

#define VEH_DURATION_DIFF(x, y) (((x) < (y)) ? ((y) - (x)) : ((x) - (y)))

enum ManchesterEvent {
    ManchesterEventShortLow = 0,
    ManchesterEventShortHigh = 2,
    ManchesterEventLongLow = 4,
    ManchesterEventLongHigh = 6,
    ManchesterEventReset = 8,
};

enum ManchesterState {
    ManchesterStateStart1 = 0,
    ManchesterStateMid1 = 1,
    ManchesterStateMid0 = 2,
    ManchesterStateStart0 = 3,
};

bool manchester_advance(ManchesterState state, ManchesterEvent event, ManchesterState *next_state, bool *data);

uint16_t veh_crc16(const uint8_t *message, size_t size, uint16_t polynomial, uint16_t init);

struct PulseStep {
    bool level;
    uint32_t duration;
};

void veh_emit_merge(std::vector<PulseStep> &up, bool level, uint32_t us);
