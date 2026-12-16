#pragma once
#include <Preferences.h>
#include "mathx.h"

constexpr int N_TOOL_SLOTS = 3;

struct Settings {
  uint32_t magic = 0x53514403;     // cambiarlo se cambia la struttura
  float accOff[3] = {0, 0, 0};
  float accScale[3] = {1, 1, 1};
  float toolAxis[N_TOOL_SLOTS][3] = {{0, 1, 0}, {0, 1, 0}, {0, 1, 0}};
  uint8_t toolSlot = 0;
  uint8_t tolIdx = 1;              // 0,5°
  uint8_t vibro = 1;
  uint8_t beep = 0;
  uint8_t flip = 0;                // schermo ruotato di 180°
  uint8_t ble = 1;
  uint8_t contrast = 200;
  uint8_t autoOffMin = 10;         // 0 = mai

  V3 tool() const {
    const float* t = toolAxis[toolSlot];
    return normalize(V3(t[0], t[1], t[2]));
  }
  void setTool(const V3& t) {
    toolAxis[toolSlot][0] = t.x;
    toolAxis[toolSlot][1] = t.y;
    toolAxis[toolSlot][2] = t.z;
  }
  V3 calibrate(const V3& raw) const {
    return V3((raw.x - accOff[0]) / accScale[0], (raw.y - accOff[1]) / accScale[1],
              (raw.z - accOff[2]) / accScale[2]);
  }
};

inline void settingsLoad(Settings& s) {
  Preferences p;
  p.begin("squadra", true);
  Settings tmp;
  size_t n = p.getBytes("cfg", &tmp, sizeof(tmp));
  p.end();
  if (n == sizeof(tmp) && tmp.magic == Settings().magic) s = tmp;
}

inline void settingsSave(const Settings& s) {
  Preferences p;
  p.begin("squadra", false);
  p.putBytes("cfg", &s, sizeof(s));
  p.end();
}
