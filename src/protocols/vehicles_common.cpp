#include "vehicles_common.h"

static const uint8_t manchester_transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
static const ManchesterState manchester_reset_state = ManchesterStateMid1;

bool manchester_advance(ManchesterState state, ManchesterEvent event, ManchesterState *next_state, bool *data) {
    bool result = false;
    ManchesterState new_state;

    if (event == ManchesterEventReset) {
        new_state = manchester_reset_state;
    } else {
        new_state = (ManchesterState)((manchester_transitions[state] >> event) & 0x3);
        if (new_state == state) {
            new_state = manchester_reset_state;
        } else if (new_state == ManchesterStateMid0) {
            if (data) *data = false;
            result = true;
        } else if (new_state == ManchesterStateMid1) {
            if (data) *data = true;
            result = true;
        }
    }

    *next_state = new_state;
    return result;
}

uint16_t veh_crc16(const uint8_t *message, size_t size, uint16_t polynomial, uint16_t init) {
    uint16_t remainder = init;
    for (size_t byte = 0; byte < size; ++byte) {
        remainder ^= (uint16_t)message[byte] << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (remainder & 0x8000) remainder = (remainder << 1) ^ polynomial;
            else remainder = (remainder << 1);
        }
    }
    return remainder;
}

void veh_emit_merge(std::vector<PulseStep> &up, bool level, uint32_t us) {
    if (!up.empty() && up.back().level == level) {
        up.back().duration += us;
        return;
    }
    up.push_back({level, us});
}
