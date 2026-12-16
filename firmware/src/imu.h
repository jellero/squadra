#pragma once
// Driver minimo per ST LSM6DSO / LSM6DSOX / LSM6DS3TR-C (registri base comuni) via I2C.
#include <Arduino.h>
#include <Wire.h>
#include "mathx.h"

class Imu {
 public:
  bool begin(TwoWire& w) {
    wire = &w;
    for (uint8_t a : {0x6A, 0x6B}) {
      addr = a;
      uint8_t id = read8(0x0F);
      if (id == 0x6C || id == 0x6A || id == 0x69) { whoami = id; break; }
      addr = 0;
    }
    if (!addr) return false;
    write8(0x12, 0x01);            // CTRL3_C: software reset
    delay(20);
    write8(0x12, 0x44);            // CTRL3_C: BDU + auto-incremento indirizzo
    write8(0x10, 0x58);            // CTRL1_XL: 208 Hz, ±4 g
    write8(0x11, 0x54);            // CTRL2_G: 208 Hz, ±500 dps
    delay(50);
    return true;
  }

  // Legge un campione se disponibile. acc in g (asse X/Y/Z del sensore), gyro in dps
  bool read(V3& acc, V3& gyroDps) {
    if ((read8(0x1E) & 0x03) == 0) return false;  // STATUS_REG: XLDA/GDA
    uint8_t b[12];
    if (!readN(0x22, b, 12)) return false;
    int16_t r[6];
    for (int i = 0; i < 6; i++) r[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
    const float G = 0.0175f;     // dps/LSB a ±500 dps
    const float A = 0.000122f;   // g/LSB a ±4 g
    gyroDps = mapAxes(V3(r[0] * G, r[1] * G, r[2] * G));
    acc = mapAxes(V3(r[3] * A, r[4] * A, r[5] * A));
    return true;
  }

  void powerDown() {
    if (!addr) return;
    write8(0x10, 0x00);
    write8(0x11, 0x00);
  }

  uint8_t id() const { return whoami; }

 private:
  TwoWire* wire = nullptr;
  uint8_t addr = 0, whoami = 0;

  // Orientamento del chip sul PCB -> assi del modulo (X destra, Y alto, Z fuori dal vetro).
  // Da adattare al layout reale: qui il chip è montato con i suoi assi allineati al modulo.
  static V3 mapAxes(const V3& s) { return V3(s.x, s.y, s.z); }

  uint8_t read8(uint8_t reg) {
    uint8_t v = 0;
    readN(reg, &v, 1);
    return v;
  }
  bool readN(uint8_t reg, uint8_t* buf, uint8_t n) {
    wire->beginTransmission(addr);
    wire->write(reg);
    if (wire->endTransmission(false) != 0) return false;
    if (wire->requestFrom((int)addr, (int)n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = wire->read();
    return true;
  }
  void write8(uint8_t reg, uint8_t v) {
    wire->beginTransmission(addr);
    wire->write(reg);
    wire->write(v);
    wire->endTransmission();
  }
};
