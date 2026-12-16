#pragma once
#include <Arduino.h>
#include "config.h"

enum BtnEvent : uint8_t { EV_NONE = 0, EV_SHORT, EV_LONG, EV_REPEAT };

class Button {
 public:
  explicit Button(int p) : pin(p) {}
  void begin() {
    pinMode(pin, INPUT_PULLUP);
    stable = lastRaw = digitalRead(pin) == LOW;
    pressedAt = changedAt = millis();
  }
  bool held() const { return stable; }
  uint32_t heldMs() const { return stable ? millis() - pressedAt : 0; }

  // Da chiamare spesso. Restituisce al massimo un evento per chiamata.
  BtnEvent poll() {
    uint32_t now = millis();
    bool raw = digitalRead(pin) == LOW;
    if (raw != lastRaw) { lastRaw = raw; changedAt = now; }
    if (raw != stable && now - changedAt >= 25) {   // antirimbalzo 25 ms
      stable = raw;
      if (stable) { pressedAt = now; longSent = false; return EV_NONE; }
      bool wasMuted = mute;
      mute = false;
      return (wasMuted || longSent) ? EV_NONE : EV_SHORT;
    }
    if (stable && !mute) {
      if (!longSent && now - pressedAt >= LONG_PRESS_MS) { longSent = true; lastRepeat = now; return EV_LONG; }
      if (longSent && now - lastRepeat >= REPEAT_MS) { lastRepeat = now; return EV_REPEAT; }
    }
    return EV_NONE;
  }
  // Ignora tutto fino al prossimo rilascio (chiamare solo a tasto premuto)
  void swallow() { mute = true; }

 private:
  int pin;
  bool lastRaw = false, stable = false, longSent = false, mute = false;
  uint32_t changedAt = 0, pressedAt = 0, lastRepeat = 0;
};
