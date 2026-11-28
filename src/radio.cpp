#include "radio.h"
#include "cc1101.h"
#include "cc1101_configs.h"
#include "protocols/ford_v1.h"
#include "protocols/protocol.h"
#include "driver/rmt_rx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define RMT_RES_HZ 1000000
#define RMT_RX_SYMBOLS 512
#define RING_SIZE 8192
#define FILTER_US 30
#define GLITCH_NS 3000
#define IDLE_NS 10000000

static bool s_present = false;

static rmt_channel_handle_t s_chan = nullptr;
static __attribute__((aligned(64))) rmt_symbol_word_t s_rxbuf[RMT_RX_SYMBOLS];
static rmt_receive_config_t s_rxcfg;

static volatile bool s_ringLevel[RING_SIZE];
static volatile uint32_t s_ringDur[RING_SIZE];
static volatile uint32_t s_ringW = 0;
static volatile uint32_t s_ringR = 0;

static QueueHandle_t s_frameQ = nullptr;
static TaskHandle_t s_task = nullptr;
static volatile bool s_running = false;

static Protocol *s_proto = nullptr;
static volatile uint32_t s_frameCount = 0;

static int s_flLevel = -1;
static uint32_t s_flDur = 0;

struct FrameMsg {
    char text[64];
};

static void antennaForFreq(float f) {
    static uint8_t ant = 200;
    if (f <= 350 && ant != 0) {
        digitalWrite(CC1101_SW1_PIN, HIGH);
        digitalWrite(CC1101_SW0_PIN, LOW);
        ant = 0;
        delay(10);
    } else if (f > 350 && f < 468 && ant != 1) {
        digitalWrite(CC1101_SW1_PIN, HIGH);
        digitalWrite(CC1101_SW0_PIN, HIGH);
        ant = 1;
        delay(10);
    } else if (f > 778 && ant != 2) {
        digitalWrite(CC1101_SW1_PIN, LOW);
        digitalWrite(CC1101_SW0_PIN, HIGH);
        ant = 2;
        delay(10);
    }
}

bool radioInit(SPIClass *spi) {
    pinMode(CC1101_SW0_PIN, OUTPUT);
    pinMode(CC1101_SW1_PIN, OUTPUT);
    cc1101_begin(spi);
    cc1101_reset();
    s_present = cc1101_present();
    if (s_present) cc1101_idle();
    return s_present;
}

bool radioPresent() { return s_present; }

static void cc1101RxPrep(float freq, const uint8_t *preset) {
    cc1101_load_preset(preset);
    cc1101_set_frequency((uint32_t)(freq * 1000000.0f));
    antennaForFreq(freq);
    cc1101_flush_rx();
    pinMode(CC1101_GDO0_PIN, INPUT);
    cc1101_rx();
}

static void feedFiltered(bool level, uint32_t dur) {
    if (dur < FILTER_US || s_flLevel == (int)level) {
        s_flDur += dur;
    } else {
        if (s_flLevel >= 0 && s_proto) s_proto->feed(s_flLevel != 0, s_flDur);
        s_flLevel = (int)level;
        s_flDur = dur;
    }
}

static void onFrame(Protocol *p, void *) {
    FrameMsg m;
    snprintf(m.text, sizeof(m.text), "%s", p->listLine().c_str());
    s_frameCount++;
    if (s_frameQ) xQueueSend(s_frameQ, &m, 0);
}

static inline void ringPush(bool level, uint32_t dur) {
    uint32_t nw = (s_ringW + 1) % RING_SIZE;
    if (nw != s_ringR) {
        s_ringLevel[s_ringW] = level;
        s_ringDur[s_ringW] = dur;
        s_ringW = nw;
    }
}

static bool on_recv_done(rmt_channel_handle_t chan, const rmt_rx_done_event_data_t *edata,
                         void *ctx) {
    for (size_t i = 0; i < edata->num_symbols; i++) {
        rmt_symbol_word_t s = edata->received_symbols[i];
        if (s.duration0) ringPush(s.level0, s.duration0);
        if (s.duration1) ringPush(s.level1, s.duration1);
    }
    if (edata->flags.is_last) rmt_receive(s_chan, s_rxbuf, sizeof(s_rxbuf), &s_rxcfg);
    return false;
}

static void rxTask(void *arg) {
    while (s_running) {
        if (s_ringR == s_ringW) {
            vTaskDelay(1);
            continue;
        }
        while (s_ringR != s_ringW) {
            bool level = s_ringLevel[s_ringR];
            uint32_t dur = s_ringDur[s_ringR];
            s_ringR = (s_ringR + 1) % RING_SIZE;
            feedFiltered(level, dur);
        }
    }
    vTaskDelete(NULL);
}

bool rxStart(float freqMHz, const uint8_t *preset) {
    if (!s_present || s_running) return false;

    cc1101RxPrep(freqMHz, preset);

    s_proto = Ford_V1_Protocol();
    s_proto->setHit(onFrame, nullptr);
    s_proto->reset();
    s_frameCount = 0;
    s_flLevel = -1;
    s_flDur = 0;
    s_ringW = 0;
    s_ringR = 0;

    s_frameQ = xQueueCreate(16, sizeof(FrameMsg));

    rmt_rx_channel_config_t ccfg = {};
    ccfg.gpio_num = (gpio_num_t)CC1101_GDO0_PIN;
    ccfg.clk_src = RMT_CLK_SRC_DEFAULT;
    ccfg.resolution_hz = RMT_RES_HZ;
    ccfg.mem_block_symbols = RMT_RX_SYMBOLS;
    ccfg.flags.with_dma = 1;
    if (rmt_new_rx_channel(&ccfg, &s_chan) != ESP_OK) {
        ccfg.flags.with_dma = 0;
        ccfg.mem_block_symbols = 192;
        if (rmt_new_rx_channel(&ccfg, &s_chan) != ESP_OK) return false;
    }

    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = on_recv_done;
    rmt_rx_register_event_callbacks(s_chan, &cbs, nullptr);

    s_rxcfg.signal_range_min_ns = GLITCH_NS;
    s_rxcfg.signal_range_max_ns = IDLE_NS;
    s_rxcfg.flags.en_partial_rx = 1;

    rmt_enable(s_chan);

    s_running = true;
    xTaskCreatePinnedToCore(rxTask, "rxTask", 8192, nullptr, 3, &s_task, 1);

    rmt_receive(s_chan, s_rxbuf, sizeof(s_rxbuf), &s_rxcfg);
    return true;
}

void rxStop() {
    if (!s_running) return;
    s_running = false;
    if (s_chan) {
        rmt_disable(s_chan);
        rmt_del_channel(s_chan);
        s_chan = nullptr;
    }
    vTaskDelay(pdMS_TO_TICKS(60));
    if (s_frameQ) {
        vQueueDelete(s_frameQ);
        s_frameQ = nullptr;
    }
    if (s_proto) {
        delete s_proto;
        s_proto = nullptr;
    }
    cc1101_idle();
}

bool rxPopFrame(char *out, size_t n) {
    if (!s_frameQ) return false;
    FrameMsg m;
    if (xQueueReceive(s_frameQ, &m, 0) != pdTRUE) return false;
    snprintf(out, n, "%s", m.text);
    return true;
}

uint32_t rxFrameCount() { return s_frameCount; }
