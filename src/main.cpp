#include <Arduino.h>
#include <TFT_eSPI.h>
#include "radio.h"
#include "battery.h"
#include "cc1101_configs.h"

#define BAR_H 24

static TFT_eSPI tft = TFT_eSPI();
static uint16_t C_BG, C_BAR, C_BAR_TXT, C_TXT, C_DIM, C_HI;

static char s_last[64] = "-";
static uint32_t s_lastFrames = 0xFFFFFFFF;
static int s_lastPct = -2;
static unsigned long s_pctMs = 0;

static void drawBattery() {
    int pct = batteryPercent();
    if (pct == s_lastPct) return;
    s_lastPct = pct;
    tft.fillRect(tft.width() - 52, 0, 52, BAR_H, C_BAR);
    char buf[8];
    if (pct >= 0) snprintf(buf, sizeof(buf), "%d%%", pct);
    else snprintf(buf, sizeof(buf), "--");
    tft.setTextFont(2);
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(C_BAR_TXT, C_BAR);
    tft.drawString(buf, tft.width() - 8, BAR_H / 2 - 1);
}

static void drawHeader() {
    tft.fillRect(0, 0, tft.width(), BAR_H, C_BAR);
    tft.setTextFont(2);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(C_BAR_TXT, C_BAR);
    tft.drawString("Doctor RX", 8, BAR_H / 2 - 1);

    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_DIM, C_BG);
    tft.drawString("Ford V1   433.92  F4", 10, BAR_H + 6);
}

static void drawStatus() {
    uint32_t fc = rxFrameCount();
    if (fc == s_lastFrames) return;
    s_lastFrames = fc;

    tft.fillRect(0, BAR_H + 28, tft.width(), tft.height() - BAR_H - 28, C_BG);

    char buf[32];
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_HI, C_BG);
    tft.setTextFont(4);
    snprintf(buf, sizeof(buf), "Frames: %lu", (unsigned long)fc);
    tft.drawString(buf, 10, BAR_H + 34);

    tft.setTextFont(2);
    tft.setTextColor(C_TXT, C_BG);
    tft.drawString("Last:", 10, BAR_H + 78);
    tft.drawString(s_last, 10, BAR_H + 98);
}

void setup() {
    Serial.begin(115200);

    pinMode(PIN_POWER_ON, OUTPUT);
    digitalWrite(PIN_POWER_ON, HIGH);
    pinMode(TFT_CS, OUTPUT);
    digitalWrite(TFT_CS, HIGH);
    pinMode(SDCARD_CS, OUTPUT);
    digitalWrite(SDCARD_CS, HIGH);

    tft.init();
    tft.setRotation(ROTATION);
    pinMode(TFT_BL, OUTPUT);
    analogWrite(TFT_BL, 255);

    C_BG = tft.color565(0, 0, 0);
    C_BAR = tft.color565(255, 130, 0);
    C_BAR_TXT = tft.color565(0, 0, 0);
    C_TXT = tft.color565(255, 140, 0);
    C_DIM = tft.color565(150, 90, 20);
    C_HI = tft.color565(255, 190, 40);

    tft.fillScreen(C_BG);
    drawHeader();

    batteryInit();

    bool ok = radioInit(&tft.getSPIinstance());
    if (!ok) {
        tft.setTextFont(2);
        tft.setTextDatum(TL_DATUM);
        tft.setTextColor(tft.color565(235, 70, 50), C_BG);
        tft.drawString("CC1101 not found", 10, BAR_H + 40);
        return;
    }
    rxStart(433.92f, preset_custom_f4);
    drawStatus();
    drawBattery();
}

void loop() {
    char f[64];
    bool got = false;
    while (rxPopFrame(f, sizeof(f))) {
        strncpy(s_last, f, sizeof(s_last) - 1);
        s_last[sizeof(s_last) - 1] = 0;
        got = true;
    }
    if (got) s_lastFrames = 0xFFFFFFFF;
    drawStatus();

    if (millis() - s_pctMs > 5000) {
        s_pctMs = millis();
        drawBattery();
    }
    delay(15);
}
