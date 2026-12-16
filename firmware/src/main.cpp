// SQUADRA - modulo di guida angolare per elettroutensili
// ESP32-C3 + IMU LSM6DSx + OLED SH1106 128x64 + 3 tasti + vibrazione + BLE
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <esp_sleep.h>
#include <sys/time.h>
#include <time.h>

#include "ble_link.h"
#include "buttons.h"
#include "config.h"
#include "imu.h"
#include "mathx.h"
#include "settings.h"

// Per l'OLED SSD1306 0,96": U8G2_SSD1306_128X64_NONAME_F_HW_I2C
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
Imu imu;
Mahony fusion;
Settings cfg;
Button btnOk(PIN_BTN_OK), btnUp(PIN_BTN_UP), btnDown(PIN_BTN_DOWN);

// ============================================================ stato sensori
bool imuOk = false;
V3 accRaw, accCal, accLP, gyroLP, gyroBias;  // g, g, g, dps, dps
uint32_t lastImuUs = 0, stillSince = 0;
bool isStill = false;
uint32_t lastActivityMs = 0;

// Media su 1 s a utensile fermo (per le calibrazioni)
struct Capture {
  bool active = false, done = false, useRaw = false;
  uint32_t start = 0;
  V3 sum;
  int n = 0;
  void begin(bool raw) { active = true; done = false; useRaw = raw; sum = V3(); n = 0; start = millis(); }
  void cancel() { active = done = false; }
  void feed(const V3& cal, const V3& raw, bool still) {
    if (!active) return;
    uint32_t now = millis();
    if (!still) { sum = V3(); n = 0; start = now; return; }
    sum = sum + (useRaw ? raw : cal);
    n++;
    if (now - start >= 1000 && n > 50) { active = false; done = true; }
  }
  V3 mean() const { return n ? sum * (1.0f / n) : V3(); }
  float progress() const { return active ? clampf((millis() - start) / 1000.0f, 0, 1) : (done ? 1 : 0); }
} cap;

// ============================================================ batteria e feedback
float vbat = 4.0f;
int batPct = 80;
bool charging = false;
uint32_t vibroOffAt = 0, lowBatSince = 0;

void vibrate(uint16_t ms) {
  if (cfg.vibro) { digitalWrite(PIN_VIBRO, HIGH); vibroOffAt = millis() + ms; }
  if (cfg.beep) tone(PIN_BUZZER, 3200, ms);
}

int batteryPercent(float v) {
  static const float V[] = {3.45f, 3.60f, 3.70f, 3.75f, 3.80f, 3.87f, 3.95f, 4.05f, 4.15f};
  static const int P[] = {0, 8, 20, 35, 50, 65, 78, 90, 100};
  if (v <= V[0]) return 0;
  for (int i = 1; i < 9; i++)
    if (v < V[i]) return P[i - 1] + (int)((P[i] - P[i - 1]) * (v - V[i - 1]) / (V[i] - V[i - 1]));
  return 100;
}

void readBattery() {
  float v = analogReadMilliVolts(PIN_VBAT) * VBAT_DIVIDER / 1000.0f;
  vbat = vbat * 0.8f + v * 0.2f;
  batPct = batteryPercent(vbat);
  charging = digitalRead(PIN_CHRG) == LOW;
}

// ============================================================ schermate
enum Screen : uint8_t {
  SCR_MENU, SCR_GUIDE, SCR_REF_SETUP, SCR_ANGLE_SET, SCR_LEVEL, SCR_CLOCK, SCR_CLOCK_SET,
  SCR_CAL_TOOL, SCR_CAL_ACC, SCR_SETTINGS, SCR_INFO
};
Screen screen = SCR_MENU;

enum MenuId { M_STRAIGHT, M_REF, M_ANGLE, M_LEVEL, M_CLOCK, M_CALTOOL, M_CALACC, M_SETTINGS, M_INFO, M_OFF, M_COUNT };
const char* MENU_LABELS[M_COUNT] = {"Fora dritto", "Rif. superficie", "Angolo",      "Livella", "Orologio",
                                    "Cal. utensile", "Cal. sensore", "Impostazioni", "Info",    "Spegni"};
int menuCur = 0;

// ---- guida
enum GuideMode : uint8_t { GM_STRAIGHT = 1, GM_REF = 2, GM_ANGLE = 3 };
GuideMode gmode = GM_STRAIGHT;
bool refLocked = false, straightVertical = false, inTol = false;
V3 dRef;              // direzione di riferimento (mondo)
uint32_t refTime = 0;
int angV = 0, angH = 0, angRefType = 0;  // angolo personalizzato; 0 = gravità, 1 = superficie
GuideOut gShow;       // valori filtrati per lo schermo
bool gLateral = true;

// ---- livella
bool levelZeroed = false;
V3 levelZero;

// ---- riferimento superficie: cattura in attesa che l'utensile sia fermo
int refPending = 0;   // 0 nessuna, 1 retro sulla superficie, 2 utensile allineato
uint32_t refPendingAt = 0;

// ---- orologio
int clkField = 0, clkH = 12, clkM = 0;

// ---- calibrazione utensile
int ctMethod = 1, ctStep = 0, ctSlot = 0;
V3 ctG[3], ctResult;
const char* ctError = nullptr;

// ---- calibrazione sensore
bool faceDone[6];
V3 faceMean[6];
int faceCapturing = -1;
float accCalOff[3], accCalSc[3], accCalRes = -1;
bool accCalSolved = false;

// ============================================================ editor a lista
struct ListItem {
  const char* label;
  int* val;            // nullptr = voce azione
  int minV, maxV;
  const char* const* names;
  const char* fmt;     // formato numerico se names == nullptr
};
struct ListEditor {
  ListItem* items;
  int n, cur = 0, top = 0;
  bool editing = false;
  ListEditor(ListItem* i, int count) : items(i), n(count) {}
};

// Restituisce l'indice della voce azione premuta, oppure -1
int listHandle(ListEditor& L, BtnEvent up, BtnEvent dn, BtnEvent ok) {
  ListItem& it = L.items[L.cur];
  if (L.editing) {
    int range = it.maxV - it.minV;
    int stepU = (up == EV_SHORT) ? 1 : (range > 20 ? 5 : 1);
    int stepD = (dn == EV_SHORT) ? 1 : (range > 20 ? 5 : 1);
    if (up) *it.val = min(it.maxV, *it.val + stepU);
    if (dn) *it.val = max(it.minV, *it.val - stepD);
    if (ok == EV_SHORT) L.editing = false;
    return -1;
  }
  if (up == EV_SHORT || up == EV_REPEAT) L.cur = (L.cur + L.n - 1) % L.n;
  if (dn == EV_SHORT || dn == EV_REPEAT) L.cur = (L.cur + 1) % L.n;
  if (ok == EV_SHORT) {
    if (L.items[L.cur].val) L.editing = true;
    else return L.cur;
  }
  return -1;
}

// ============================================================ disegno
void drawBattery(int x, int y) {
  u8g2.drawFrame(x, y, 14, 7);
  u8g2.drawBox(x + 14, y + 2, 2, 3);
  int w = (batPct * 12 + 50) / 100;
  u8g2.drawBox(x + 1, y + 1, w, 5);
  if (charging) {  // piccolo fulmine
    u8g2.setDrawColor(2);
    u8g2.drawLine(x + 8, y + 1, x + 5, y + 4);
    u8g2.drawLine(x + 5, y + 4, x + 9, y + 3);
    u8g2.drawLine(x + 9, y + 3, x + 6, y + 6);
    u8g2.setDrawColor(1);
  }
}

void drawHeader(const char* title) {
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawBox(0, 0, 128, 11);
  u8g2.setDrawColor(0);
  u8g2.drawUTF8(2, 9, title);
  u8g2.setDrawColor(1);
  u8g2.setDrawColor(0);
  u8g2.drawBox(108, 1, 19, 9);
  u8g2.setDrawColor(1);
  drawBattery(109, 2);
}

// Testo su più righe separate da '\n'
void drawLines(int x, int y, const char* s, int lineH = 10) {
  char buf[32];
  while (*s) {
    int i = 0;
    while (*s && *s != '\n' && i < 31) buf[i++] = *s++;
    buf[i] = 0;
    if (*s == '\n') s++;
    u8g2.drawUTF8(x, y, buf);
    y += lineH;
  }
}

void drawDegrees(int x, int y, float v, const uint8_t* font) {
  char b[12];
  if (fabsf(v) < 99.95f) snprintf(b, sizeof b, "%.1f", v);
  else snprintf(b, sizeof b, "%.0f", v);
  u8g2.setFont(font);
  u8g2.drawStr(x, y, b);
  int w = u8g2.getStrWidth(b);
  u8g2.drawCircle(x + w + 4, y - u8g2.getAscent() + 3, 2);
}

void drawList(ListEditor& L, const char* title) {
  drawHeader(title);
  u8g2.setFont(u8g2_font_6x10_tf);
  const int rows = 4;
  if (L.cur < L.top) L.top = L.cur;
  if (L.cur >= L.top + rows) L.top = L.cur - rows + 1;
  for (int r = 0; r < rows && L.top + r < L.n; r++) {
    int i = L.top + r, y = 23 + r * 13;
    ListItem& it = L.items[i];
    bool sel = i == L.cur;
    if (sel) { u8g2.drawBox(0, y - 10, 128, 13); u8g2.setDrawColor(0); }
    u8g2.drawUTF8(3, y, it.label);
    if (it.val) {
      char b[16];
      if (it.names) snprintf(b, sizeof b, "%s", it.names[*it.val]);
      else snprintf(b, sizeof b, it.fmt, *it.val);
      int w = u8g2.getUTF8Width(b);
      int x = 124 - w;
      u8g2.drawUTF8(x, y, b);
      if (sel && L.editing) { u8g2.drawUTF8(x - 8, y, "<"); u8g2.drawUTF8(126 - 1, y, ">"); }
    }
    u8g2.setDrawColor(1);
  }
}

// Scala non lineare del mirino: fine vicino a zero
int bullseyeR(float deg) { return (int)(30.0f * (1.0f - expf(-deg / 4.0f)) + 0.5f); }

void drawGuideScreen(const char* label, const char* hint) {
  const int cx = 31, cy = 32;
  float tol = TOLERANCES[cfg.tolIdx];
  u8g2.drawCircle(cx, cy, 30);
  u8g2.drawCircle(cx, cy, bullseyeR(5));
  int rt = max(2, bullseyeR(tol));
  for (int i = -30; i <= 30; i += 4) { u8g2.drawPixel(cx + i, cy); u8g2.drawPixel(cx, cy + i); }
  if (inTol) u8g2.drawDisc(cx, cy, rt + 1);
  else u8g2.drawCircle(cx, cy, rt);

  // Il punto indica dove inclinare l'utensile
  float sgn = cfg.flip ? -1.f : 1.f;
  float r = bullseyeR(gShow.total);
  float dx = 0, dy = 0;
  if (gShow.total > 1e-3f) { dx = sgn * gShow.ex / gShow.total; dy = sgn * gShow.ey / gShow.total; }
  int px = cx + (int)lroundf(r * dx), py = cy - (int)lroundf(r * dy);
  if (!gLateral) { px = cx; u8g2.drawHLine(cx - 30, cy - 1, 61); }
  u8g2.setDrawColor(inTol ? 0 : 1);
  u8g2.drawDisc(px, py, 3);
  u8g2.setDrawColor(1);
  if (inTol) u8g2.drawCircle(px, py, 3);

  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawUTF8(67, 9, label);
  drawBattery(111, 1);
  drawDegrees(67, 37, gShow.total, u8g2_font_logisoso20_tn);
  u8g2.setFont(u8g2_font_5x8_tf);
  char b[24];
  float v = sgn * gShow.ey, h = sgn * gShow.ex;
  if (gLateral) snprintf(b, sizeof b, "V%+.1f H%+.1f", v, h);
  else snprintf(b, sizeof b, "V%+.1f H --", v);
  u8g2.drawStr(67, 49, b);
  bool driftWarn = refLocked && millis() - refTime > REF_DRIFT_WARN_MS;
  if (driftWarn && (millis() / 500) % 2) u8g2.drawStr(67, 63, "RIFAI RIF!");
  else u8g2.drawUTF8(67, 63, hint);
}

// ============================================================ guida: obiettivo
V3 targetWorld(const V3& tW, bool& lateral) {
  float elev = asinf(clampf(tW.z, -1, 1)) * RAD2DEG;
  switch (gmode) {
    case GM_STRAIGHT:
      if (refLocked) { lateral = true; return dRef; }
      if (straightVertical && fabsf(elev) < 40) straightVertical = false;
      if (!straightVertical && fabsf(elev) > 50) straightVertical = true;
      if (straightVertical) { lateral = true; return elev < 0 ? V3(0, 0, -1) : V3(0, 0, 1); }
      lateral = false;
      return sameHeadingWithElevation(tW, 0);
    case GM_REF:
      lateral = true;
      return dRef;
    case GM_ANGLE:
    default:
      if (refLocked) { lateral = true; return offsetFromRef(dRef, angV, angH); }
      lateral = false;
      return sameHeadingWithElevation(tW, angV);
  }
}

void lockRef(const V3& d) {
  dRef = normalize(d);
  refLocked = true;
  refTime = millis();
  vibrate(60);
}

void enterGuide(GuideMode m) {
  gmode = m;
  inTol = false;
  gShow = GuideOut();
  screen = SCR_GUIDE;
}

void updateGuide() {
  V3 tD = cfg.tool();
  V3 tW = fusion.toWorld(tD);
  V3 dW = targetWorld(tW, gLateral);
  GuideOut g = computeGuide(tD, fusion.toDevice(dW));
  const float k = 0.4f;  // filtro di visualizzazione
  gShow.ex += (g.ex - gShow.ex) * k;
  gShow.ey += (g.ey - gShow.ey) * k;
  gShow.total += (g.total - gShow.total) * k;
  float tol = TOLERANCES[cfg.tolIdx];
  if (!inTol && gShow.total < tol) { inTol = true; vibrate(80); }
  else if (inTol && gShow.total > tol * TOL_HYSTERESIS) inTol = false;
}

// ============================================================ sensore
void serviceImu() {
  if (!imuOk) return;
  uint32_t nowUs = micros();
  if (nowUs - lastImuUs < IMU_PERIOD_US) return;
  V3 a, g;
  if (!imu.read(a, g)) return;
  float dt = (nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;
  if (dt > 0.05f) dt = 0.05f;

  accRaw = a;
  accCal = cfg.calibrate(a);
  gyroLP = gyroLP + (g - gyroLP) * 0.1f;
  accLP = accLP + (accCal - accLP) * clampf(dt / 0.25f, 0, 1);

  uint32_t ms = millis();
  bool stillNow = norm(g - gyroLP) < 0.8f && norm(g - gyroBias) < 5.0f && norm(accCal - accLP) < 0.03f;
  if (stillNow) { if (!stillSince) stillSince = ms; }
  else { stillSince = 0; lastActivityMs = ms; }
  isStill = stillNow && ms - stillSince > 1500;
  if (isStill) gyroBias = gyroBias + (g - gyroBias) * 0.01f;

  fusion.update((g - gyroBias) * DEG2RAD, accCal, dt, isStill);
  cap.feed(accCal, accRaw, stillNow);
}

// ============================================================ spegnimento
void goToSleep(bool showMsg) {
  if (showMsg) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawUTF8(30, 36, "Spegnimento");
    u8g2.sendBuffer();
    delay(700);
  }
  u8g2.setPowerSave(1);
  imu.powerDown();
  ble::end();
  digitalWrite(PIN_VIBRO, LOW);
  noTone(PIN_BUZZER);
  while (digitalRead(PIN_BTN_OK) == LOW) delay(10);
  delay(50);
  esp_deep_sleep_enable_gpio_wakeup(1ULL << PIN_BTN_OK, ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_deep_sleep_start();
}

// ============================================================ liste
const char* const N_OFFON[] = {"No", "Si'"};
const char* const N_TOL[] = {"0,2°", "0,5°", "1°", "2°"};
const char* const N_FLIP[] = {"Normale", "Ruotato"};
const char* const N_AUTOOFF[] = {"Mai", "5 min", "10 min", "20 min", "30 min"};
const int AUTOOFF_MIN[] = {0, 5, 10, 20, 30};
const char* const N_REFTYPE[] = {"Gravita'", "Superficie"};
const char* const N_METHOD[] = {"Supporto", "Mandrino", "Batteria"};
const char* const N_SLOT[] = {"1", "2", "3"};

int sTol, sVibro, sBeep, sFlip, sContrast, sAutoOff, sBle, sSlot;
ListItem settingsItems[] = {
    {"Tolleranza", &sTol, 0, 3, N_TOL, nullptr},
    {"Vibrazione", &sVibro, 0, 1, N_OFFON, nullptr},
    {"Cicalino", &sBeep, 0, 1, N_OFFON, nullptr},
    {"Schermo", &sFlip, 0, 1, N_FLIP, nullptr},
    {"Contrasto", &sContrast, 1, 10, nullptr, "%d"},
    {"Spegn. auto", &sAutoOff, 0, 4, N_AUTOOFF, nullptr},
    {"Bluetooth", &sBle, 0, 1, N_OFFON, nullptr},
    {"Profilo utensile", &sSlot, 0, 2, N_SLOT, nullptr},
    {"Salva ed esci", nullptr, 0, 0, nullptr, nullptr},
};
ListEditor settingsList{settingsItems, 9};

ListItem angleItems[] = {
    {"Rispetto a", &angRefType, 0, 1, N_REFTYPE, nullptr},
    {"Verticale", &angV, -90, 90, nullptr, "%+d°"},
    {"Laterale", &angH, -90, 90, nullptr, "%+d°"},
    {"Avvia", nullptr, 0, 0, nullptr, nullptr},
};
ListEditor angleList{angleItems, 4};

ListItem calToolItems[] = {
    {"Profilo", &ctSlot, 0, 2, N_SLOT, nullptr},
    {"Metodo", &ctMethod, 0, 2, N_METHOD, nullptr},
    {"Avvia", nullptr, 0, 0, nullptr, nullptr},
};
ListEditor calToolList{calToolItems, 3};

void applyDisplaySettings() {
  u8g2.setDisplayRotation(cfg.flip ? U8G2_R2 : U8G2_R0);
  u8g2.setContrast(cfg.contrast);
}

void openSettings() {
  sTol = cfg.tolIdx; sVibro = cfg.vibro; sBeep = cfg.beep; sFlip = cfg.flip;
  sContrast = max(1, (cfg.contrast + 12) / 25); sBle = cfg.ble; sSlot = cfg.toolSlot;
  sAutoOff = 2;
  for (int i = 0; i < 5; i++) if (AUTOOFF_MIN[i] == cfg.autoOffMin) sAutoOff = i;
  settingsList.cur = settingsList.top = 0;
  settingsList.editing = false;
  screen = SCR_SETTINGS;
}

void saveSettingsFromList() {
  bool bleWas = cfg.ble;
  cfg.tolIdx = sTol; cfg.vibro = sVibro; cfg.beep = sBeep; cfg.flip = sFlip;
  cfg.contrast = min(255, sContrast * 25); cfg.autoOffMin = AUTOOFF_MIN[sAutoOff];
  cfg.ble = sBle; cfg.toolSlot = sSlot;
  settingsSave(cfg);
  applyDisplaySettings();
  if (cfg.ble && !bleWas) ble::begin(DEVICE_NAME);
  if (!cfg.ble && bleWas) ble::end();
}

// ============================================================ gestione tasti per schermata
void onMenu(BtnEvent up, BtnEvent dn, BtnEvent ok) {
  if (up == EV_SHORT || up == EV_REPEAT) menuCur = (menuCur + M_COUNT - 1) % M_COUNT;
  if (dn == EV_SHORT || dn == EV_REPEAT) menuCur = (menuCur + 1) % M_COUNT;
  if (ok != EV_SHORT) return;
  refLocked = false;
  switch (menuCur) {
    case M_STRAIGHT: straightVertical = false; enterGuide(GM_STRAIGHT); break;
    case M_REF: gmode = GM_REF; refPending = 0; screen = SCR_REF_SETUP; break;
    case M_ANGLE: angleList.cur = 0; angleList.editing = false; screen = SCR_ANGLE_SET; break;
    case M_LEVEL: levelZeroed = false; screen = SCR_LEVEL; break;
    case M_CLOCK: screen = SCR_CLOCK; break;
    case M_CALTOOL: ctStep = 0; ctSlot = cfg.toolSlot; ctError = nullptr; calToolList.cur = 0; screen = SCR_CAL_TOOL; break;
    case M_CALACC:
      for (int i = 0; i < 6; i++) faceDone[i] = false;
      faceCapturing = -1; accCalSolved = false; cap.cancel();
      screen = SCR_CAL_ACC;
      break;
    case M_SETTINGS: openSettings(); break;
    case M_INFO: screen = SCR_INFO; break;
    case M_OFF: goToSleep(true); break;
  }
}

void onGuide(BtnEvent ok) {
  if (ok != EV_SHORT) return;
  V3 tW = fusion.toWorld(cfg.tool());
  if (gmode == GM_REF || (gmode == GM_ANGLE && angRefType == 1)) {
    refPending = 0;
    screen = SCR_REF_SETUP;   // rifai il riferimento
  } else if (refLocked) {
    refLocked = false;
    vibrate(30);
  } else if (gmode == GM_STRAIGHT && straightVertical) {
    // in verticale la guida è già completa: niente da bloccare
  } else {
    lockRef(sameHeadingWithElevation(tW, 0));  // blocca la direzione orizzontale attuale
  }
}

void onRefSetup(BtnEvent up, BtnEvent ok) {
  if (refPending) {
    // cattura appena fermo, o comunque dopo 3 s
    if (isStill || millis() - refPendingAt > 3000) {
      V3 d = refPending == 1 ? fusion.toWorld(V3(0, 0, -1)) : fusion.toWorld(cfg.tool());
      refPending = 0;
      lockRef(d);
      enterGuide(gmode == GM_ANGLE && angRefType == 1 ? GM_ANGLE : GM_REF);
    }
    return;
  }
  if (ok == EV_SHORT) { refPending = 1; refPendingAt = millis(); }
  if (up == EV_SHORT) { refPending = 2; refPendingAt = millis(); }
}

void onAngleSet(BtnEvent up, BtnEvent dn, BtnEvent ok) {
  int a = listHandle(angleList, up, dn, ok);
  if (a == 3) {
    refLocked = false;
    gmode = GM_ANGLE;
    if (angRefType == 1) { refPending = 0; screen = SCR_REF_SETUP; }
    else enterGuide(GM_ANGLE);
  }
}

void onLevel(BtnEvent ok) {
  if (ok != EV_SHORT) return;
  if (levelZeroed) levelZeroed = false;
  else { levelZero = normalize(accLP); levelZeroed = true; }
  vibrate(40);
}

void onClock(BtnEvent ok) {
  if (ok != EV_SHORT) return;
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  clkH = t.tm_hour; clkM = t.tm_min; clkField = 0;
  screen = SCR_CLOCK_SET;
}

void onClockSet(BtnEvent up, BtnEvent dn, BtnEvent ok) {
  int* f = clkField == 0 ? &clkH : &clkM;
  int mod = clkField == 0 ? 24 : 60;
  if (up) *f = (*f + 1) % mod;
  if (dn) *f = (*f + mod - 1) % mod;
  if (ok == EV_SHORT) {
    if (clkField == 0) { clkField = 1; return; }
    time_t now = time(nullptr);
    struct tm t;
    localtime_r(&now, &t);
    if (t.tm_year < 124) { t.tm_year = 126; t.tm_mon = 0; t.tm_mday = 1; }  // data sconosciuta
    t.tm_hour = clkH; t.tm_min = clkM; t.tm_sec = 0; t.tm_isdst = -1;
    struct timeval tv = {mktime(&t), 0};
    settimeofday(&tv, nullptr);
    screen = SCR_CLOCK;
  }
}

int ctStepsFor(int method) { return method == 1 ? 2 : (method == 2 ? 3 : 0); }

void finishToolCal() {
  ctError = nullptr;
  if (ctMethod == 0) { ctResult = V3(0, 1, 0); return; }
  V3 g1 = normalize(ctG[0]), g2 = normalize(ctG[1]);
  if (ctMethod == 1) {
    if (angleBetween(g1, g2) > 10) { ctError = "Il trapano si e'\ninclinato: ripeti"; return; }
    ctResult = -normalize(g1 + g2);
  } else {
    V3 c = cross(g1, g2);
    if (norm(c) < 0.5f) { ctError = "Pose troppo simili:\nripeti"; return; }
    ctResult = normalize(c);
    float s = dot(ctResult, -normalize(ctG[2]));
    if (fabsf(s) < 0.5f) { ctError = "Punta non abbastanza\nverso il basso"; return; }
    if (s < 0) ctResult = -ctResult;
  }
}

void onCalTool(BtnEvent up, BtnEvent dn, BtnEvent ok) {
  int nSteps = ctStepsFor(ctMethod);
  if (ctStep == 0) {
    if (listHandle(calToolList, up, dn, ok) == 2) {
      ctStep = 1;
      if (nSteps == 0) { finishToolCal(); ctStep = 99; }
    }
    return;
  }
  if (ctStep == 99) {
    if (ok == EV_SHORT) {
      if (!ctError) {
        cfg.toolSlot = ctSlot;
        cfg.setTool(ctResult);
        settingsSave(cfg);
        vibrate(150);
        screen = SCR_MENU;
      } else { ctStep = 1; cap.cancel(); }
    }
    return;
  }
  // passi di cattura
  if (cap.done) {
    cap.done = false;
    ctG[ctStep - 1] = cap.mean();
    vibrate(80);
    if (ctStep == nSteps) { finishToolCal(); ctStep = 99; }
    else ctStep++;
    return;
  }
  if (ok == EV_SHORT && !cap.active) cap.begin(false);
}

void onCalAcc(BtnEvent ok) {
  if (accCalSolved) {
    if (ok == EV_SHORT && accCalRes >= 0 && accCalRes < 0.003f) {
      for (int i = 0; i < 3; i++) { cfg.accOff[i] = accCalOff[i]; cfg.accScale[i] = accCalSc[i]; }
      settingsSave(cfg);
      vibrate(150);
      screen = SCR_MENU;
    } else if (ok == EV_SHORT) {
      for (int i = 0; i < 6; i++) faceDone[i] = false;
      accCalSolved = false;
    }
    return;
  }
  // faccia attuale: asse dominante della lettura grezza
  int ax = 0;
  for (int i = 1; i < 3; i++) if (fabsf(accRaw[i]) > fabsf(accRaw[ax])) ax = i;
  int face = ax * 2 + (accRaw[ax] < 0 ? 1 : 0);
  if (cap.done) {
    cap.done = false;
    if (face == faceCapturing) { faceMean[face] = cap.mean(); faceDone[face] = true; vibrate(80); }
    faceCapturing = -1;
  }
  if (!cap.active && !faceDone[face] && fabsf(accRaw[ax]) > 0.8f && isStill) {
    faceCapturing = face;
    cap.begin(true);
  }
  if (cap.active && face != faceCapturing) { cap.cancel(); faceCapturing = -1; }
  bool all = true;
  for (int i = 0; i < 6; i++) all &= faceDone[i];
  if (all) {
    accCalRes = solveAccelCal(faceMean, 6, accCalOff, accCalSc);
    accCalSolved = true;
  }
}

// ============================================================ disegno per schermata
void drawMenu() {
  drawHeader(DEVICE_NAME);
  u8g2.setFont(u8g2_font_6x10_tf);
  int top = constrain(menuCur - 1, 0, M_COUNT - 4);
  for (int r = 0; r < 4; r++) {
    int i = top + r, y = 23 + r * 13;
    if (i == menuCur) { u8g2.drawBox(0, y - 10, 124, 13); u8g2.setDrawColor(0); }
    u8g2.drawUTF8(4, y, MENU_LABELS[i]);
    u8g2.setDrawColor(1);
  }
  int sb = 12 + (52 - 10) * menuCur / (M_COUNT - 1);  // barra di scorrimento
  u8g2.drawBox(126, sb, 2, 10);
}

void drawGuide() {
  const char* label = "";
  const char* hint = "";
  switch (gmode) {
    case GM_STRAIGHT:
      label = refLocked ? "DRITTO+" : (straightVertical ? "PIOMBO" : "ORIZZ.");
      hint = straightVertical && !refLocked ? "" : (refLocked ? "OK=sblocca" : "OK=blocca H");
      break;
    case GM_REF: label = "SUPERF."; hint = "OK=rifai rif"; break;
    case GM_ANGLE:
      label = "ANGOLO";
      hint = angRefType == 1 ? "OK=rifai rif" : (refLocked ? "OK=sblocca" : "OK=blocca H");
      break;
  }
  drawGuideScreen(label, hint);
}

void drawRefSetup() {
  drawHeader("Riferimento");
  u8g2.setFont(u8g2_font_6x10_tf);
  if (refPending) {
    drawLines(4, 30, "Tieni fermo...");
    u8g2.drawFrame(4, 44, 120, 8);
    u8g2.drawBox(6, 46, (int)(116 * clampf((millis() - refPendingAt) / 1500.0f, 0, 1)), 4);
    return;
  }
  drawLines(2, 23, "Retro del modulo sulla\nsuperficie:  OK\nUtensile gia' allineato:\nSU");
}

void drawLevel() {
  V3 a = normalize(accLP);
  bool flat = fabsf(a.z) > 0.707f;
  u8g2.setFont(u8g2_font_6x10_tf);
  drawBattery(111, 1);
  char b[24];
  if (flat) {
    float ax, ay;
    if (levelZeroed) {
      // angoli relativi allo zero: differenza tra i due vettori nei piani XZ e YZ
      ax = (atan2f(a.x, fabsf(a.z)) - atan2f(levelZero.x, fabsf(levelZero.z))) * RAD2DEG;
      ay = (atan2f(a.y, fabsf(a.z)) - atan2f(levelZero.y, fabsf(levelZero.z))) * RAD2DEG;
    } else {
      ax = atan2f(a.x, fabsf(a.z)) * RAD2DEG;
      ay = atan2f(a.y, fabsf(a.z)) * RAD2DEG;
    }
    float s = cfg.flip ? -1 : 1;
    const int cx = 31, cy = 32;
    u8g2.drawCircle(cx, cy, 30);
    u8g2.drawCircle(cx, cy, 6);
    float tot = sqrtf(ax * ax + ay * ay);
    float r = bullseyeR(tot);
    int px = cx + (tot > 1e-3f ? (int)(s * r * ax / tot) : 0);
    int py = cy - (tot > 1e-3f ? (int)(s * r * ay / tot) : 0);
    u8g2.drawCircle(px, py, 5);  // la bolla va verso il lato alto
    u8g2.drawUTF8(67, 9, levelZeroed ? "LIV. REL" : "LIVELLA");
    drawDegrees(67, 37, tot, u8g2_font_logisoso20_tn);
    u8g2.setFont(u8g2_font_5x8_tf);
    snprintf(b, sizeof b, "X%+.1f Y%+.1f", s * ax, s * ay);
    u8g2.drawStr(67, 49, b);
  } else {
    // in costa: angolo nel piano dello schermo
    float ang = atan2f(a.x, a.y) * RAD2DEG;
    if (levelZeroed) ang -= atan2f(levelZero.x, levelZero.y) * RAD2DEG;
    if (ang > 180) ang -= 360;
    if (ang < -180) ang += 360;
    float dev = ang - 90.0f * roundf(ang / 90.0f);   // scarto dal multiplo di 90° più vicino
    float rr = ang * DEG2RAD;  // la linea resta orizzontale nel mondo (anche a schermo ruotato)
    int cx = 31, cy = 34;
    u8g2.drawLine(cx - (int)(28 * cosf(rr)), cy - (int)(28 * sinf(rr)), cx + (int)(28 * cosf(rr)), cy + (int)(28 * sinf(rr)));
    u8g2.drawCircle(cx, cy, 3);
    u8g2.drawUTF8(67, 9, levelZeroed ? "COSTA REL" : "COSTA");
    drawDegrees(67, 37, fabsf(ang), u8g2_font_logisoso20_tn);
    u8g2.setFont(u8g2_font_5x8_tf);
    snprintf(b, sizeof b, "a 90: %+.1f", dev);
    u8g2.drawStr(67, 49, b);
  }
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(67, 63, levelZeroed ? "OK=assoluto" : "OK=zero");
}

void drawClock(bool setting) {
  drawHeader(setting ? "Imposta ora" : "Orologio");
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  bool valid = t.tm_year >= 124;
  char b[16];
  u8g2.setFont(u8g2_font_logisoso28_tn);
  if (setting) snprintf(b, sizeof b, "%02d:%02d", clkH, clkM);
  else if (valid) snprintf(b, sizeof b, "%02d:%02d", t.tm_hour, t.tm_min);
  else snprintf(b, sizeof b, "--:--");
  int w = u8g2.getStrWidth(b);
  int x = (128 - w) / 2;
  u8g2.drawStr(x, 48, b);
  if (setting && (millis() / 300) % 2) {  // campo in modifica lampeggiante
    int fx = clkField == 0 ? x : x + u8g2.getStrWidth("00:");
    u8g2.drawBox(fx, 51, u8g2.getStrWidth("00"), 2);
  }
  u8g2.setFont(u8g2_font_5x8_tf);
  if (setting) u8g2.drawStr(4, 63, "SU/GIU cambia  OK avanti");
  else if (valid) {
    strftime(b, sizeof b, "%d/%m/%Y", &t);
    u8g2.drawStr(4, 63, b);
    u8g2.drawStr(84, 63, "OK=imposta");
  } else u8g2.drawStr(4, 63, "Ora non impostata: OK");
}

void drawCalTool() {
  char title[24];
  snprintf(title, sizeof title, "Cal. utensile %d", ctSlot + 1);
  if (ctStep == 0) { drawList(calToolList, "Cal. utensile"); return; }
  drawHeader(title);
  u8g2.setFont(u8g2_font_6x10_tf);
  if (ctStep == 99) {
    if (ctError) { drawLines(2, 24, ctError); u8g2.drawUTF8(2, 60, "OK = ripeti"); return; }
    char b[32];
    snprintf(b, sizeof b, "Asse %+.2f %+.2f %+.2f", ctResult.x, ctResult.y, ctResult.z);
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(2, 24, b);
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawUTF8(2, 40, "OK = salva");
    u8g2.drawUTF8(2, 52, "Lungo OK = annulla");
    return;
  }
  static const char* const STEP_MANDRINO[] = {
      "Togli la punta.\nTrapano in piedi sul\nmandrino, fermo. OK",
      "Ruota il trapano di\nmezzo giro sul\nmandrino. OK"};
  static const char* const STEP_BATTERIA[] = {
      "Trapano in piedi\nsulla batteria,\nfermo. OK",
      "Trapano sdraiato su\nun fianco, fermo. OK",
      "Punta verso il basso\n(a occhio), fermo. OK"};
  const char* txt = ctMethod == 1 ? STEP_MANDRINO[ctStep - 1] : STEP_BATTERIA[ctStep - 1];
  drawLines(2, 23, txt);
  if (cap.active) {
    u8g2.drawFrame(4, 54, 120, 8);
    u8g2.drawBox(6, 56, (int)(116 * cap.progress()), 4);
  }
}

void drawCalAcc() {
  drawHeader("Cal. sensore");
  u8g2.setFont(u8g2_font_6x10_tf);
  if (accCalSolved) {
    char b[32];
    if (accCalRes < 0) drawLines(2, 24, "Calcolo fallito.\nOK = ripeti");
    else {
      snprintf(b, sizeof b, "Residuo %.1f mg", accCalRes * 1000);
      u8g2.drawUTF8(2, 24, b);
      if (accCalRes < 0.003f) drawLines(2, 40, "OK = salva\nLungo OK = annulla");
      else drawLines(2, 40, "Troppo alto: pose\nnon ferme. OK=ripeti");
    }
    return;
  }
  drawLines(2, 22, "Appoggia fermo su\nogni faccia:", 9);
  static const char* const F[] = {"X+", "X-", "Y+", "Y-", "Z+", "Z-"};
  for (int i = 0; i < 6; i++) {
    int x = 4 + i * 20, y = 42;
    if (faceDone[i]) { u8g2.drawBox(x, y, 18, 12); u8g2.setDrawColor(0); }
    else u8g2.drawFrame(x, y, 18, 12);
    u8g2.drawStr(x + 3, y + 10, F[i]);
    u8g2.setDrawColor(1);
    if (i == faceCapturing) u8g2.drawBox(x, y + 13, (int)(18 * cap.progress()), 2);
  }
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 63, "Lungo OK = annulla");
}

void drawInfo() {
  drawHeader("Info");
  u8g2.setFont(u8g2_font_5x8_tf);
  char b[40];
  snprintf(b, sizeof b, "FW %s  IMU 0x%02X", FW_VERSION, imu.id());
  u8g2.drawStr(2, 20, b);
  snprintf(b, sizeof b, "Batt %.2fV %d%% %s", vbat, batPct, charging ? "carica" : "");
  u8g2.drawStr(2, 29, b);
  V3 t = cfg.tool();
  snprintf(b, sizeof b, "Ut.%d %+.3f %+.3f %+.3f", cfg.toolSlot + 1, t.x, t.y, t.z);
  u8g2.drawStr(2, 38, b);
  snprintf(b, sizeof b, "Off mg %+.0f %+.0f %+.0f", cfg.accOff[0] * 1000, cfg.accOff[1] * 1000, cfg.accOff[2] * 1000);
  u8g2.drawStr(2, 47, b);
  snprintf(b, sizeof b, "Bias dps %+.2f %+.2f %+.2f", gyroBias.x, gyroBias.y, gyroBias.z);
  u8g2.drawStr(2, 56, b);
  snprintf(b, sizeof b, "BLE %s %s", cfg.ble ? "on" : "off", ble::connected() ? "connesso" : "");
  u8g2.drawStr(2, 64, b);
}

// Invia il buffer una riga di tile alla volta, servendo l'IMU tra una riga e l'altra
void flushDisplay() {
  for (uint8_t row = 0; row < 8; row++) {
    u8g2.updateDisplayArea(0, row, 16, 1);
    serviceImu();
  }
}

// ============================================================ BLE
void processBle() {
  BleCommands& c = ble::commands();
  if (c.hasTime) {
    struct timeval tv = {(time_t)c.epoch, 0};
    settimeofday(&tv, nullptr);
    c.hasTime = false;
  }
  if (c.hasTarget) {
    angV = constrain(c.thV10 / 10, -90, 90);
    angH = constrain(c.thH10 / 10, -90, 90);
    c.hasTarget = false;
  }
  if (c.captureRef) {
    c.captureRef = false;
    if (screen == SCR_GUIDE) lockRef(fusion.toWorld(cfg.tool()));
  }
  if (c.locate) {
    c.locate = false;
    digitalWrite(PIN_VIBRO, HIGH);
    vibroOffAt = millis() + 500;
  }
}

void sendBle() {
  if (!cfg.ble) return;
  AnglePacket p{};
  p.mode = screen == SCR_GUIDE ? (uint8_t)gmode : 0;
  if (screen == SCR_GUIDE) {
    p.flags = (inTol ? 1 : 0) | (gLateral ? 2 : 0);
    p.errV = (int16_t)lroundf(gShow.ey * 100);
    p.errH = (int16_t)lroundf(gShow.ex * 100);
    p.errTot = (int16_t)lroundf(gShow.total * 100);
  }
  p.battery = batPct;
  ble::sendAngles(p);
}

// ============================================================ setup / loop
void setup() {
  setCpuFrequencyMhz(80);
  pinMode(PIN_BTN_OK, INPUT_PULLUP);

  // Risveglio: OK va tenuto premuto 0,8 s, altrimenti si torna a dormire
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) {
    uint32_t t0 = millis();
    while (digitalRead(PIN_BTN_OK) == LOW && millis() - t0 < 800) delay(5);
    if (millis() - t0 < 800) {
      esp_deep_sleep_enable_gpio_wakeup(1ULL << PIN_BTN_OK, ESP_GPIO_WAKEUP_GPIO_LOW);
      esp_deep_sleep_start();
    }
  }

  pinMode(PIN_VIBRO, OUTPUT);
  digitalWrite(PIN_VIBRO, LOW);
  pinMode(PIN_CHRG, INPUT_PULLUP);
  analogReadResolution(12);

  Serial.begin(115200);
  settingsLoad(cfg);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  u8g2.setBusClock(400000);
  u8g2.begin();
  applyDisplaySettings();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_logisoso16_tr);
  u8g2.drawStr(18, 36, DEVICE_NAME);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(18, 52, "v" FW_VERSION " - non muovere");
  u8g2.sendBuffer();

  imuOk = imu.begin(Wire);
  if (imuOk) {
    // stima iniziale bias giroscopio e gravità (0,5 s)
    V3 gs, as;
    int n = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < 500) {
      V3 a, g;
      if (imu.read(a, g)) { gs = gs + g; as = as + a; n++; }
      delay(4);
    }
    if (n) {
      gyroBias = gs * (1.0f / n);
      if (norm(gyroBias) > 5) gyroBias = V3();  // si stava muovendo: lo stimerà più tardi
      gyroLP = gyroBias;
      accCal = accLP = cfg.calibrate(as * (1.0f / n));
      fusion.initFromAccel(accCal);
    }
    lastImuUs = micros();
  }

  setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);  // Europa centrale con ora legale
  tzset();

  btnOk.begin(); btnUp.begin(); btnDown.begin();
  if (btnOk.held()) btnOk.swallow();  // il tasto usato per accendere

  readBattery();
  vbat = analogReadMilliVolts(PIN_VBAT) * VBAT_DIVIDER / 1000.0f;
  batPct = batteryPercent(vbat);
  if (cfg.ble) ble::begin(DEVICE_NAME);
  lastActivityMs = millis();
}

void loop() {
  serviceImu();
  uint32_t now = millis();

  BtnEvent up = btnUp.poll(), dn = btnDown.poll(), ok = btnOk.poll();
  if (up || dn || ok) lastActivityMs = now;

  // Lungo OK: indietro al menu (dal menu, tenendo 3 s: spegni)
  if (ok == EV_LONG && screen != SCR_MENU) {
    if (screen == SCR_SETTINGS) saveSettingsFromList();
    cap.cancel();
    refLocked = false;
    refPending = 0;
    screen = SCR_MENU;
    btnOk.swallow();
    ok = EV_NONE;
  }
  if (screen == SCR_MENU && btnOk.held() && btnOk.heldMs() > POWER_OFF_HOLD_MS) goToSleep(true);

  if (!imuOk && screen != SCR_MENU && screen != SCR_CLOCK && screen != SCR_CLOCK_SET &&
      screen != SCR_SETTINGS && screen != SCR_INFO)
    screen = SCR_MENU;

  switch (screen) {
    case SCR_MENU: onMenu(up, dn, ok); break;
    case SCR_GUIDE: onGuide(ok); break;
    case SCR_REF_SETUP: onRefSetup(up, ok); break;
    case SCR_ANGLE_SET: onAngleSet(up, dn, ok); break;
    case SCR_LEVEL: onLevel(ok); break;
    case SCR_CLOCK: onClock(ok); break;
    case SCR_CLOCK_SET: onClockSet(up, dn, ok); break;
    case SCR_CAL_TOOL: onCalTool(up, dn, ok); break;
    case SCR_CAL_ACC: onCalAcc(ok); break;
    case SCR_SETTINGS:
      if (listHandle(settingsList, up, dn, ok) == 8) { saveSettingsFromList(); screen = SCR_MENU; }
      break;
    case SCR_INFO: break;
  }

  processBle();

  if (vibroOffAt && (int32_t)(now - vibroOffAt) >= 0) { digitalWrite(PIN_VIBRO, LOW); vibroOffAt = 0; }

  static uint32_t lastBat = 0;
  if (now - lastBat > 2000) {
    lastBat = now;
    readBattery();
    if (vbat < VBAT_CUTOFF && !charging) {
      if (!lowBatSince) lowBatSince = now;
      if (now - lowBatSince > 10000) goToSleep(true);
    } else lowBatSince = 0;
  }

  // Spegnimento automatico e contrasto ridotto se inattivo
  uint32_t idle = now - lastActivityMs;
  if (cfg.autoOffMin && idle > cfg.autoOffMin * 60000UL && !charging && !ble::connected()) goToSleep(true);
  static bool dimmed = false;
  bool wantDim = idle > DIM_AFTER_MS;
  if (wantDim != dimmed) { dimmed = wantDim; u8g2.setContrast(dimmed ? 8 : cfg.contrast); }

  static uint32_t lastUi = 0;
  if (now - lastUi >= UI_PERIOD_MS) {
    lastUi = now;
    if (screen == SCR_GUIDE) updateGuide();
    u8g2.clearBuffer();
    if (!imuOk && screen == SCR_MENU && (now / 1000) % 3 == 0) {
      drawHeader("ERRORE");
      u8g2.setFont(u8g2_font_6x10_tf);
      drawLines(2, 26, "Sensore IMU non\ntrovato: controlla\nI2C (SDA 6, SCL 7)");
    } else {
      switch (screen) {
        case SCR_MENU: drawMenu(); break;
        case SCR_GUIDE: drawGuide(); break;
        case SCR_REF_SETUP: drawRefSetup(); break;
        case SCR_ANGLE_SET: drawList(angleList, "Angolo"); break;
        case SCR_LEVEL: drawLevel(); break;
        case SCR_CLOCK: drawClock(false); break;
        case SCR_CLOCK_SET: drawClock(true); break;
        case SCR_CAL_TOOL: drawCalTool(); break;
        case SCR_CAL_ACC: drawCalAcc(); break;
        case SCR_SETTINGS: drawList(settingsList, "Impostazioni"); break;
        case SCR_INFO: drawInfo(); break;
      }
    }
    flushDisplay();
    sendBle();
  }
}
