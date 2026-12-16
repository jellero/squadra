#pragma once
#include <Arduino.h>

#pragma pack(push, 1)
struct AnglePacket {
  uint8_t mode;
  uint8_t flags;       // bit0 in tolleranza, bit1 laterale guidata
  int16_t errV;        // gradi x100
  int16_t errH;
  int16_t errTot;
  uint8_t battery;     // %
};
#pragma pack(pop)

// Comandi ricevuti dal BLE (scritti nel task NimBLE, letti dal loop principale)
struct BleCommands {
  volatile bool hasTime = false;
  volatile uint32_t epoch = 0;
  volatile bool hasTarget = false;
  volatile int16_t thV10 = 0, thH10 = 0;
  volatile bool captureRef = false;
  volatile bool locate = false;
};

namespace ble {
void begin(const char* name);
void end();
bool connected();
void sendAngles(const AnglePacket& p);
BleCommands& commands();
}  // namespace ble
