// TFT face, drawn on core 0 so slow SPI writes never delay the balance loop on core 1.
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "face.h"

// ---- EDIT for your wiring and panel ----
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_MOSI 11
#define TFT_SCLK 12
#define TFT_W   240
#define TFT_H   240
#define TFT_ROT   2

static Adafruit_ST7789 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);
static portMUX_TYPE faceMux = portMUX_INITIALIZER_UNLOCKED;
static FaceInput faceShared{};

inline void facePublish(const FaceInput& f) {
  portENTER_CRITICAL(&faceMux); faceShared = f; portEXIT_CRITICAL(&faceMux);
}

static void faceTask(void*) {
  MoodPicker picker;
  Mood last = MOOD_COUNT;
  bool lastBlink = false;
  for (;;) {
    portENTER_CRITICAL(&faceMux); FaceInput f = faceShared; portEXIT_CRITICAL(&faceMux);
    f.now_ms = millis();
    const Mood m = picker.pick(f);
    const bool canBlink = m == NEUTRAL || m == LOOK_LEFT || m == LOOK_RIGHT || m == WORRIED || m == FOCUSED;
    const bool blink = canBlink && (f.now_ms % 3500) < 150;
    if (m != last || blink != lastBlink) {       // redraw only on change
      drawFace(tft, TFT_W, TFT_H, m, blink);
      last = m; lastBlink = blink;
    }
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

inline void faceBegin() {
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(TFT_W, TFT_H);
  tft.setRotation(TFT_ROT);
  tft.fillScreen(0);
  xTaskCreatePinnedToCore(faceTask, "face", 4096, nullptr, 1, nullptr, 0);
}
