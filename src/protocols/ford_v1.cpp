#include "ford_v1.h"
#include "protocol.h"
#include <string.h>

static const uint32_t TE_SHORT = 65;
static const uint32_t TE_LONG = 130;

#define FORD_V1_DELTA_LONG 36U
#define FORD_V1_DELTA_DATASYNC 39U
#define FORD_V1_SILENCE_LONG_MULT 3U
#define FORD_V1_PREAMBLE_MIN 50
#define FORD_V1_DATA_BITS 136

#define FORD_V1_ENC_BURST_COUNT 6U
#define FORD_V1_ENC_PREAMBLE_PAIRS 400U
#define FORD_V1_ENC_SYNC_SHORT_US 65U
#define FORD_V1_ENC_SYNC_LONG_US 130U
#define FORD_V1_ENC_GAP_REPEAT_US 50000U
#define FORD_V1_ENC_GAP_LAST_US 260U

static const uint8_t ford_v1_burst_pkt4_vals[6] = {0x08, 0x00, 0x10, 0x08, 0x00, 0x10};

static inline uint16_t ford_v1_crc16(const uint8_t *d, size_t len) {
    return veh_crc16(d, len, 0x1021, 0x0000);
}

static void ford_v1_decode_with_flag(uint8_t *raw, size_t len, uint8_t flag_byte) {
    if (len < 9) return;
    if (flag_byte) {
        uint8_t xor_byte = raw[7];
        for (int i = 1; i < 7; i++) raw[i] ^= xor_byte;
    } else {
        uint8_t xor_byte = raw[6];
        for (int i = 1; i < 6; i++) raw[i] ^= xor_byte;
        raw[7] ^= xor_byte;
    }
    uint8_t b6 = raw[6];
    uint8_t b7 = raw[7];
    raw[6] = (b6 & 0xAA) | (b7 & 0x55);
    raw[7] = (b7 & 0xAA) | (b6 & 0x55);
}

static uint8_t ford_v1_decode_flag_from_endbyte(uint8_t endbyte) {
    uint8_t parity = 0;
    while (endbyte) {
        parity ^= (endbyte & 1U);
        endbyte >>= 1U;
    }
    return parity & 1U;
}

static void ford_v1_encode_inverse_block(uint8_t block[9]) {
    uint8_t sum = 0;
    for (size_t i = 1; i <= 7; i++) sum = (uint8_t)(sum + block[i]);

    const uint8_t p6 = block[6];
    const uint8_t p7 = block[7];
    const uint8_t post6 = (uint8_t)((p6 & 0xAAU) | (p7 & 0x55U));
    const uint8_t post7 = (uint8_t)((p7 & 0xAAU) | (p6 & 0x55U));
    const uint8_t xorv = (uint8_t)(post6 ^ post7);

    uint8_t xor_byte;
    if ((__builtin_popcount((unsigned)sum) & 1) != 0) {
        block[6] = xorv;
        block[7] = post7;
        xor_byte = post7;
    } else {
        block[6] = post6;
        block[7] = xorv;
        xor_byte = post6;
    }
    for (size_t i = 1; i <= 5; i++) block[i] ^= xor_byte;
}

static void ford_v1_encode_air_9bytes(const uint8_t *plain9, uint8_t *air9_out) {
    uint8_t block[9];
    memcpy(block, plain9, 9);
    ford_v1_encode_inverse_block(block);
    memcpy(air9_out, block, 9);
}

static void ford_v1_fields_from_plain(const uint8_t plain9[9], uint32_t *serial_out,
                                      uint8_t *btn_out, uint32_t *cnt_out) {
    *serial_out = ((uint32_t)plain9[1] << 24) | ((uint32_t)plain9[2] << 16) |
                  ((uint32_t)plain9[3] << 8) | plain9[0];
    *btn_out = (plain9[5] >> 4) & 0x0F;
    *cnt_out = ((plain9[5] & 0x0F) << 16) | (plain9[6] << 8) | plain9[7];
}

static bool ford_v1_button_valid(uint8_t btn, bool allow_sync) {
    return (btn == 1U) || (btn == 2U) || (btn == 4U) || (btn == 8U) || (allow_sync && (btn == 0U));
}

static bool ford_v1_plain_fields_valid(const uint8_t plain9[9], bool allow_sync) {
    uint32_t serial = 0, cnt = 0;
    uint8_t btn = 0;
    ford_v1_fields_from_plain(plain9, &serial, &btn, &cnt);
    if (!ford_v1_button_valid(btn, allow_sync)) return false;
    if (serial == 0U || serial == 0xFFFFFFFFU) return false;
    return cnt <= 0xFFFFFU;
}

static bool ford_v1_select_plain_from_raw(const uint8_t *raw, uint8_t plain9_out[9]) {
    const uint8_t *const air9 = &raw[6];
    const uint8_t preferred_flag = ford_v1_decode_flag_from_endbyte(air9[8]);
    const uint8_t flags[2] = {preferred_flag, (uint8_t)(preferred_flag ^ 1U)};

    for (size_t i = 0; i < 2; i++) {
        uint8_t cand[9];
        memcpy(cand, air9, 9);
        ford_v1_decode_with_flag(cand, 9, flags[i]);
        if ((cand[3] == raw[5]) && (cand[4] == raw[6]) && ford_v1_plain_fields_valid(cand, true)) {
            memcpy(plain9_out, cand, 9);
            return true;
        }
    }
    for (size_t i = 0; i < 2; i++) {
        uint8_t cand[9], reair[9];
        memcpy(cand, air9, 9);
        ford_v1_decode_with_flag(cand, 9, flags[i]);
        ford_v1_encode_air_9bytes(cand, reair);
        if ((memcmp(reair, air9, 9) == 0) && ford_v1_plain_fields_valid(cand, false)) {
            memcpy(plain9_out, cand, 9);
            return true;
        }
    }
    return false;
}

static const char *ford_v1_button_name(uint8_t btn) {
    switch (btn) {
    case 0: return "Sync";
    case 1: return "Lock";
    case 2: return "Unlock";
    case 4: return "Trunk";
    case 8: return "Panic";
    default: return "??";
    }
}

static void ford_v1_raw_from_keys(uint64_t key1, uint64_t key2, uint8_t raw_out[FORD_V1_DATA_BYTES]) {
    for (int i = 0; i < 7; i++) raw_out[i] = (uint8_t)((key1 >> (48 - i * 8)) & 0xFFU);
    for (int i = 0; i < 8; i++) raw_out[7 + i] = (uint8_t)((key2 >> (56 - i * 8)) & 0xFFU);
}

static uint64_t ford_v1_u64_be(const uint8_t key8[8]) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v = (v << 8) | (uint64_t)key8[i];
    return v;
}

static uint64_t ford_v1_u64_legacy(const uint8_t key8[8]) {
    uint64_t stored = ford_v1_u64_be(key8);
    return ((uint64_t)__builtin_bswap32((uint32_t)(stored >> 32)) << 32) |
           (uint64_t)__builtin_bswap32((uint32_t)(stored & 0xFFFFFFFFU));
}

enum {
    V1StepReset = 0,
    V1StepPreamble = 1,
    V1StepSync = 2,
    V1StepData = 3,
};

void FordV1::reset() {
    _parser_step = V1StepReset;
    _decode_data = 0;
    _decode_count_bit = 0;
    _byte_count = 0;
    memset(raw_bytes, 0, sizeof(raw_bytes));
    _preamble_count = 0;
    _sync_event_idx = 0;
    _sync_event_count = 0;
    memset(_sync_events, 0, sizeof(_sync_events));
    manchester_advance(_manchester, ManchesterEventReset, &_manchester, NULL);
}

bool FordV1::processData() {
    uint8_t *raw = raw_bytes;
    uint8_t orig[FORD_V1_DATA_BYTES];
    memcpy(orig, raw, FORD_V1_DATA_BYTES);

    uint16_t calc_crc = ford_v1_crc16(&raw[3], 12);
    uint16_t recv_crc = ((uint16_t)raw[15] << 8) | raw[16];
    if (recv_crc != calc_crc) {
        memcpy(raw, orig, FORD_V1_DATA_BYTES);
        for (size_t i = 0; i < FORD_V1_DATA_BYTES; i++) raw[i] = ~raw[i];
        calc_crc = ford_v1_crc16(&raw[3], 12);
        recv_crc = ((uint16_t)raw[15] << 8) | raw[16];
    }
    if (recv_crc != calc_crc) return false;

    uint8_t decoded[9];
    if (!ford_v1_select_plain_from_raw(raw, decoded)) return false;

    crc_calc = ford_v1_crc16(&raw[3], 12);

    key1 = 0;
    for (int i = 0; i < 7; i++) key1 = (key1 << 8) | raw[i];
    key2 = 0;
    for (int i = 0; i < 8; i++) key2 = (key2 << 8) | raw[7 + i];

    memcpy(plain9, decoded, 9);
    ford_v1_fields_from_plain(decoded, &serial, &btn, &cnt);
    encryptionSupported = true;
    return true;
}

bool FordV1::tryLastByteVariants() {
    if (_byte_count != 16U) {
        reset();
        return false;
    }
    if ((uint8_t)(_decode_count_bit + 0x7AU) > 1U) {
        reset();
        return false;
    }
    const uint8_t shift = (uint8_t)(FORD_V1_DATA_BITS - _decode_count_bit);
    const uint8_t variants = (uint8_t)(1U << shift);
    uint8_t saved[16];
    memcpy(saved, raw_bytes, sizeof(saved));
    const uint32_t partial = _decode_data;

    for (uint8_t variant = 0; variant < variants; variant++) {
        memcpy(raw_bytes, saved, sizeof(saved));
        raw_bytes[16] = (uint8_t)(((uint8_t)partial << shift) | variant);
        if (processData()) {
            if (_oncomplete) _oncomplete(_ocx);
            reset();
            return true;
        }
    }
    reset();
    return false;
}

void FordV1::feed(bool level, uint32_t duration) {
    switch (_parser_step) {
    case V1StepReset:
        if (VEH_DURATION_DIFF(duration, TE_LONG) < FORD_V1_DELTA_LONG) {
            _parser_step = V1StepPreamble;
            _preamble_count = 1;
        }
        break;

    case V1StepPreamble:
        if (VEH_DURATION_DIFF(duration, TE_LONG) < FORD_V1_DELTA_LONG) {
            _preamble_count++;
        } else if (VEH_DURATION_DIFF(duration, TE_SHORT) < FORD_V1_DELTA_DATASYNC) {
            if (_preamble_count >= FORD_V1_PREAMBLE_MIN) {
                _sync_event_idx = 0;
                _sync_event_count = 1;
                _sync_events[0] = (uint8_t)(level ? ManchesterEventShortHigh : ManchesterEventShortLow);
                _parser_step = V1StepSync;
            } else {
                _parser_step = V1StepReset;
            }
        } else {
            if (_preamble_count < FORD_V1_PREAMBLE_MIN) _parser_step = V1StepReset;
        }
        break;

    case V1StepSync: {
        uint8_t ev;
        bool is_short = false;
        if (VEH_DURATION_DIFF(duration, TE_SHORT) < FORD_V1_DELTA_DATASYNC) {
            ev = (uint8_t)(level ? ManchesterEventShortHigh : ManchesterEventShortLow);
            is_short = true;
        } else if (VEH_DURATION_DIFF(duration, TE_LONG) < FORD_V1_DELTA_DATASYNC) {
            ev = (uint8_t)(level ? ManchesterEventLongHigh : ManchesterEventLongLow);
        } else {
            _parser_step = V1StepPreamble;
            break;
        }

        _sync_event_idx++;
        if (is_short) _sync_event_count++;
        if (_sync_event_idx < 8) _sync_events[_sync_event_idx] = ev;

        if (_sync_event_count > 2) {
            _decode_data = 0;
            _decode_count_bit = 0;
            _byte_count = 0;
            memset(raw_bytes, 0, sizeof(raw_bytes));
            manchester_advance(_manchester, ManchesterEventReset, &_manchester, NULL);
            if (_sync_events[0] == (uint8_t)ManchesterEventShortLow)
                _manchester = ManchesterStateMid0;

            _parser_step = V1StepData;
            for (uint8_t i = 0; i <= _sync_event_idx && i < 8; i++) {
                bool data_bit;
                if (manchester_advance(_manchester, (ManchesterEvent)_sync_events[i], &_manchester,
                                       &data_bit)) {
                    _decode_data = (_decode_data << 1) | (data_bit ? 1 : 0);
                    _decode_count_bit++;
                    if ((_decode_count_bit & 7) == 0) {
                        uint8_t byte_val = (uint8_t)(_decode_data & 0xFF);
                        if (_byte_count < FORD_V1_DATA_BYTES) raw_bytes[_byte_count++] = byte_val;
                        _decode_data = 0;
                    }
                }
            }
            break;
        }
        if (_sync_event_idx >= 7) _parser_step = V1StepPreamble;
        break;
    }

    case V1StepData: {
        ManchesterEvent event;
        if (VEH_DURATION_DIFF(duration, TE_SHORT) < FORD_V1_DELTA_DATASYNC) {
            event = level ? ManchesterEventShortHigh : ManchesterEventShortLow;
        } else if (VEH_DURATION_DIFF(duration, TE_LONG) < FORD_V1_DELTA_DATASYNC) {
            event = level ? ManchesterEventLongHigh : ManchesterEventLongLow;
        } else {
            (void)tryLastByteVariants();
            break;
        }

        bool data_bit;
        if (manchester_advance(_manchester, event, &_manchester, &data_bit)) {
            _decode_data = (_decode_data << 1) | (data_bit ? 1 : 0);
            _decode_count_bit++;
            if ((_decode_count_bit & 7) == 0) {
                uint8_t byte_val = (uint8_t)(_decode_data & 0xFF);
                if (_byte_count < FORD_V1_DATA_BYTES) raw_bytes[_byte_count++] = byte_val;
                _decode_data = 0;
                if (_byte_count > 16) {
                    if (processData()) {
                        if (_oncomplete) _oncomplete(_ocx);
                    }
                    reset();
                }
            }
        }
        break;
    }
    }
}

bool FordV1::recomputeFromKeys() {
    uint8_t raw[FORD_V1_DATA_BYTES];
    uint8_t plain[9];

    uint8_t key1b[8], key2b[8];
    for (int i = 0; i < 8; i++) key1b[i] = (uint8_t)(key1 >> (56 - i * 8));
    for (int i = 0; i < 8; i++) key2b[i] = (uint8_t)(key2 >> (56 - i * 8));

    for (unsigned attempt = 0; attempt < 2; attempt++) {
        uint64_t k1 = (attempt == 0) ? ford_v1_u64_be(key1b) : ford_v1_u64_legacy(key1b);
        uint64_t k2 = (attempt == 0) ? ford_v1_u64_be(key2b) : ford_v1_u64_legacy(key2b);
        ford_v1_raw_from_keys(k1, k2, raw);
        raw[15] = (uint8_t)((crc_calc >> 8) & 0xFFU);
        raw[16] = (uint8_t)(crc_calc & 0xFFU);

        uint16_t calc = ford_v1_crc16(&raw[3], 12);
        uint16_t recv = ((uint16_t)raw[15] << 8) | raw[16];
        uint8_t work[FORD_V1_DATA_BYTES];
        memcpy(work, raw, FORD_V1_DATA_BYTES);
        if (recv != calc) {
            for (size_t i = 0; i < FORD_V1_DATA_BYTES; i++) work[i] = ~raw[i];
            calc = ford_v1_crc16(&work[3], 12);
            recv = ((uint16_t)work[15] << 8) | work[16];
        }
        if (recv == calc && ford_v1_select_plain_from_raw(work, plain)) {
            key1 = k1;
            key2 = k2;
            memcpy(raw_bytes, work, FORD_V1_DATA_BYTES);
            memcpy(plain9, plain, 9);
            ford_v1_fields_from_plain(plain, &serial, &btn, &cnt);
            encryptionSupported = true;
            return true;
        }
    }

    key1 = ford_v1_u64_be(key1b);
    key2 = ford_v1_u64_be(key2b);
    ford_v1_raw_from_keys(key1, key2, raw_bytes);
    raw_bytes[15] = (uint8_t)((crc_calc >> 8) & 0xFFU);
    raw_bytes[16] = (uint8_t)(crc_calc & 0xFFU);
    encryptionSupported = false;
    return false;
}

static void ford_v1_plain_apply_fields(uint8_t *plain9, uint32_t serial, uint8_t btn, uint32_t cnt) {
    uint8_t chk = (uint8_t)(plain9[8] - plain9[6] - plain9[7] - plain9[5]);
    plain9[0] = (uint8_t)(serial & 0xFFU);
    plain9[1] = (uint8_t)((serial >> 24) & 0xFFU);
    plain9[2] = (uint8_t)((serial >> 16) & 0xFFU);
    plain9[3] = (uint8_t)((serial >> 8) & 0xFFU);
    plain9[5] = (uint8_t)(((btn & 0x0FU) << 4) | ((cnt >> 16) & 0x0FU));
    plain9[6] = (uint8_t)((cnt >> 8) & 0xFFU);
    plain9[7] = (uint8_t)(cnt & 0xFFU);
    plain9[8] = (uint8_t)(chk + plain9[7] + plain9[6] + plain9[5]);
}

void FordV1::applyFields(uint32_t newSerial, uint8_t newBtn, uint32_t newCnt) {
    uint8_t work[9];
    memcpy(work, plain9, 9);
    ford_v1_plain_apply_fields(work, newSerial, newBtn & 0x0F, newCnt & 0xFFFFF);
    memcpy(plain9, work, 9);

    uint8_t raw_tx[FORD_V1_DATA_BYTES];
    ford_v1_raw_from_keys(key1, key2, raw_tx);
    raw_tx[15] = (uint8_t)((crc_calc >> 8) & 0xFF);
    raw_tx[16] = (uint8_t)(crc_calc & 0xFF);
    uint8_t air9[9];
    ford_v1_encode_air_9bytes(work, air9);
    memcpy(&raw_tx[6], air9, 9);
    uint16_t c = ford_v1_crc16(&raw_tx[3], 12);
    raw_tx[15] = (uint8_t)(c >> 8);
    raw_tx[16] = (uint8_t)(c & 0xFF);

    key1 = 0;
    for (int i = 0; i < 7; i++) key1 = (key1 << 8) | raw_tx[i];
    key2 = 0;
    for (int i = 0; i < 8; i++) key2 = (key2 << 8) | raw_tx[7 + i];
    serial = newSerial;
    btn = newBtn & 0x0F;
    cnt = newCnt & 0xFFFFF;
    crc_calc = c;
    memcpy(raw_bytes, raw_tx, FORD_V1_DATA_BYTES);
}

std::vector<PulseStep> FordV1::buildUpload(uint32_t newSerial, uint8_t newBtn, uint32_t newCnt) {
    applyFields(newSerial, newBtn, newCnt);

    std::vector<PulseStep> up;
    for (uint8_t burst = 0; burst < FORD_V1_ENC_BURST_COUNT; burst++) {
        uint8_t pkt[FORD_V1_DATA_BYTES];
        memcpy(pkt, raw_bytes, FORD_V1_DATA_BYTES);
        pkt[4] = ford_v1_burst_pkt4_vals[burst];
        uint16_t crcw = ford_v1_crc16(&pkt[3], 12);
        pkt[15] = (uint8_t)(crcw >> 8);
        pkt[16] = (uint8_t)(crcw & 0xFFU);

        for (size_t i = 0; i < FORD_V1_ENC_PREAMBLE_PAIRS; i++) {
            veh_emit_merge(up, true, FORD_V1_ENC_SYNC_LONG_US);
            veh_emit_merge(up, false, FORD_V1_ENC_SYNC_LONG_US);
        }
        veh_emit_merge(up, true, FORD_V1_ENC_SYNC_LONG_US);
        veh_emit_merge(up, false, FORD_V1_ENC_SYNC_SHORT_US);

        for (size_t by = 0; by < FORD_V1_DATA_BYTES; by++) {
            uint8_t b = pkt[by];
            for (int bit_i = 7; bit_i >= 0; bit_i--) {
                bool bit = ((b >> bit_i) & 1U) != 0U;
                veh_emit_merge(up, bit, FORD_V1_ENC_SYNC_SHORT_US);
                veh_emit_merge(up, !bit, FORD_V1_ENC_SYNC_SHORT_US);
            }
        }
        veh_emit_merge(up, false,
                       (burst + 1U == FORD_V1_ENC_BURST_COUNT) ? FORD_V1_ENC_GAP_LAST_US
                                                               : FORD_V1_ENC_GAP_REPEAT_US);
    }
    return up;
}

String FordV1::getString() const {
    char buf[128];
    String out;
    const uint16_t crc16 = crc_calc & 0xFFFF;

    uint8_t raw[FORD_V1_DATA_BYTES];
    ford_v1_raw_from_keys(key1, key2, raw);
    raw[15] = (uint8_t)((crc_calc >> 8) & 0xFF);
    raw[16] = (uint8_t)(crc_calc & 0xFF);
    uint16_t check_crc = ford_v1_crc16(&raw[3], 12);
    bool crc_ok = (check_crc == crc16);

    snprintf(buf, sizeof(buf), "%s 136bit\r\n", FORD_V1_NAME);
    out += buf;
    snprintf(buf, sizeof(buf), "Key1:%014llX%06llX\r\nKey2:%010llX%04lX\r\n",
             (unsigned long long)key1, (unsigned long long)(key2 >> 40),
             (unsigned long long)(key2 & 0xFFFFFFFFFFULL), (unsigned long)crc16);
    out += buf;

    if (encryptionSupported) {
        const char *btn_name = ford_v1_button_name(btn);
        snprintf(buf, sizeof(buf), "Sn:%08lX Btn:%02X [%s]\r\n", (unsigned long)serial, btn,
                 btn_name);
        out += buf;
        snprintf(buf, sizeof(buf), "Cnt:%05lX CRC:%04lX [%s]\r\n", (unsigned long)cnt,
                 (unsigned long)crc16, crc_ok ? "OK" : "ERR");
        out += buf;
    } else {
        uint32_t device_id = ((uint32_t)raw[3] << 24) | ((uint32_t)raw[4] << 16) |
                             ((uint32_t)raw[5] << 8) | raw[6];
        snprintf(buf, sizeof(buf), "Sn:%08lX Btn:%02X\r\n", (unsigned long)device_id, 0);
        out += buf;
        snprintf(buf, sizeof(buf), "CRC:%04lX [%s]\r\nEncryption not supported !\r\n",
                 (unsigned long)crc16, crc_ok ? "OK" : "ERR");
        out += buf;
    }
    return out;
}

String FordV1::toBruce(uint32_t frequency) const {
    char buf[80];
    String s;
    s += "Bruce Vehicle Key\n";
    s += "Protocol: " FORD_V1_NAME "\n";
    s += "Freq: " + String(frequency) + "\n";
    snprintf(buf, sizeof(buf), "Key1: %016llX\n", (unsigned long long)key1);
    s += buf;
    snprintf(buf, sizeof(buf), "Key2: %016llX\n", (unsigned long long)key2);
    s += buf;
    snprintf(buf, sizeof(buf), "Crc: %04X\n", (unsigned)(crc_calc & 0xFFFF));
    s += buf;
    snprintf(buf, sizeof(buf), "Serial: %08lX\n", (unsigned long)serial);
    s += buf;
    snprintf(buf, sizeof(buf), "Btn: %02X\n", btn);
    s += buf;
    snprintf(buf, sizeof(buf), "Cnt: %05lX\n", (unsigned long)cnt);
    s += buf;
    return s;
}

static bool v1_bruce_field(const String &data, const char *key, String &out) {
    String tag = String(key) + ":";
    int idx = data.indexOf(tag);
    if (idx < 0) return false;
    int eol = data.indexOf('\n', idx);
    out = data.substring(idx + tag.length(), eol < 0 ? data.length() : eol);
    out.trim();
    return true;
}

bool FordV1::fromBruce(const String &data, FordV1 &out, uint32_t &frequency) {
    if (data.indexOf("Protocol: " FORD_V1_NAME) < 0) return false;
    out.reset();

    String v;
    if (!v1_bruce_field(data, "Key1", v)) return false;
    out.key1 = (uint64_t)strtoull(v.c_str(), NULL, 16);
    if (!v1_bruce_field(data, "Key2", v)) return false;
    out.key2 = (uint64_t)strtoull(v.c_str(), NULL, 16);
    if (v1_bruce_field(data, "Crc", v)) out.crc_calc = (uint16_t)strtoul(v.c_str(), NULL, 16);

    out.recomputeFromKeys();

    if (v1_bruce_field(data, "Freq", v)) frequency = (uint32_t)v.toInt();
    return true;
}

class FordV1Proto : public Protocol {
public:
    FordV1Proto() { f.setComplete(&trampoline, this); }

    const char *name() const override { return FORD_V1_NAME; }
    void reset() override { f.reset(); }
    void feed(bool level, uint32_t duration) override { f.feed(level, duration); }
    void setHit(HitFn fn, void *ctx) override {
        _hit = fn;
        _hitctx = ctx;
    }

    String info() const override { return f.getString(); }
    String listLine() const override {
        char b[56];
        snprintf(b, sizeof(b), "%s %08lX %s %lX", name(), (unsigned long)f.serial, buttonName(),
                 (unsigned long)f.cnt);
        return String(b);
    }
    String signature() const override {
        String s = "V1:";
        char h[3];
        for (int i = 0; i <= FORD_V1_DATA_BYTES; i++) {
            snprintf(h, sizeof(h), "%02X", f.raw_bytes[i]);
            s += h;
        }
        return s;
    }

    int buttonCount() const override { return 4; }
    const char *buttonLabel(int i) const override { return LABELS[i]; }
    int currentButton() const override {
        for (int i = 0; i < 4; i++)
            if (f.btn == VALS[i]) return i;
        return -1;
    }
    void setButton(int i) override { f.applyFields(f.serial, VALS[i], f.cnt); }

    uint32_t counter() const override { return f.cnt; }
    void setCounter(uint32_t c) override { f.applyFields(f.serial, f.btn, c & 0xFFFFF); }

    std::vector<PulseStep> buildTx() override { return f.buildUpload(f.serial, f.btn, f.cnt); }

    String serialize() const override {
        char b[56];
        snprintf(b, sizeof(b), "key1=%016llX key2=%016llX crc=%04X", (unsigned long long)f.key1,
                 (unsigned long long)f.key2, (unsigned)(f.crc_calc & 0xFFFF));
        return String(b);
    }
    bool deserialize(const String &s) override {
        unsigned long long k1 = 0, k2 = 0;
        unsigned crc = 0;
        if (sscanf(s.c_str(), "key1=%llX key2=%llX crc=%X", &k1, &k2, &crc) < 2) return false;
        f.reset();
        f.key1 = (uint64_t)k1;
        f.key2 = (uint64_t)k2;
        f.crc_calc = (uint16_t)crc;
        f.recomputeFromKeys();
        return true;
    }

    Protocol *clone() const override {
        FordV1Proto *p = new FordV1Proto();
        *p = *this;
        p->f.setComplete(&trampoline, p);
        return p;
    }

private:
    FordV1 f;
    HitFn _hit = nullptr;
    void *_hitctx = nullptr;
    static constexpr uint8_t VALS[4] = {1, 2, 4, 8};
    static constexpr const char *LABELS[4] = {"Lock", "Unlock", "Trunk", "Panic"};

    static void trampoline(void *ctx) {
        FordV1Proto *self = (FordV1Proto *)ctx;
        if (self->_hit) self->_hit(self, self->_hitctx);
    }
    const char *buttonName() const {
        for (int i = 0; i < 4; i++)
            if (f.btn == VALS[i]) return LABELS[i];
        return "?";
    }
};

constexpr uint8_t FordV1Proto::VALS[4];
constexpr const char *FordV1Proto::LABELS[4];

Protocol *Ford_V1_Protocol() { return new FordV1Proto(); }
