#pragma once
#include <Arduino.h>

#define FW_VERSION "0.1.0"
#define DEVICE_NAME "SQUADRA"

// ---- Pin (ESP32-C3) ----
constexpr int PIN_I2C_SDA  = 6;
constexpr int PIN_I2C_SCL  = 7;
constexpr int PIN_BTN_OK   = 3;   // deve stare tra GPIO0..5: risveglia dal deep sleep
constexpr int PIN_BTN_UP   = 4;
constexpr int PIN_BTN_DOWN = 5;
constexpr int PIN_VBAT     = 0;   // ADC1_CH0, partitore 1:2
constexpr int PIN_BUZZER   = 1;
constexpr int PIN_VIBRO    = 10;
constexpr int PIN_CHRG     = 20;  // stato caricatore, basso = in carica

// ---- Tempi ----
constexpr uint32_t IMU_PERIOD_US = 1000000UL / 208;  // 208 Hz
constexpr uint32_t UI_PERIOD_MS  = 40;               // 25 Hz
constexpr uint32_t LONG_PRESS_MS = 700;
constexpr uint32_t REPEAT_MS     = 120;
constexpr uint32_t POWER_OFF_HOLD_MS = 3000;
constexpr uint32_t DIM_AFTER_MS  = 30000;            // contrasto ridotto se fermo e senza tasti
constexpr uint32_t REF_DRIFT_WARN_MS = 120000;       // avviso deriva laterale

// ---- Batteria ----
constexpr float VBAT_DIVIDER = 2.0f;
constexpr float VBAT_CUTOFF  = 3.45f;

// ---- Guida ----
constexpr float TOLERANCES[] = {0.2f, 0.5f, 1.0f, 2.0f};
constexpr int   N_TOLERANCES = 4;
constexpr float TOL_HYSTERESIS = 1.3f;
