#pragma once
// Matematica vettoriale, quaternioni, fusione Mahony e funzioni di guida.
// Solo C++ standard: compilabile anche su PC per i test.
#include <math.h>

constexpr float RAD2DEG = 57.29577951f;
constexpr float DEG2RAD = 0.01745329252f;

struct V3 {
  float x = 0, y = 0, z = 0;
  V3() {}
  V3(float a, float b, float c) : x(a), y(b), z(c) {}
  V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  V3 operator*(float k) const { return {x * k, y * k, z * k}; }
  V3 operator-() const { return {-x, -y, -z}; }
  float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
inline float dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float norm(const V3& a) { return sqrtf(dot(a, a)); }
inline V3 normalize(const V3& a) {
  float n = norm(a);
  return n > 1e-9f ? a * (1.0f / n) : V3(0, 0, 1);
}
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float angleBetween(const V3& a, const V3& b) {  // gradi, a e b unitari
  return acosf(clampf(dot(a, b), -1.f, 1.f)) * RAD2DEG;
}
// Rotazione di v attorno all'asse unitario k di un angolo (rad), formula di Rodrigues
inline V3 rotateAxis(const V3& v, const V3& k, float ang) {
  float c = cosf(ang), s = sinf(ang);
  return v * c + cross(k, v) * s + k * (dot(k, v) * (1 - c));
}

// Quaternione: rotazione modulo -> mondo (v_w = q v_d q*)
struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
};
inline V3 qRotate(const Quat& q, const V3& v) {  // modulo -> mondo
  V3 u(q.x, q.y, q.z);
  V3 t = cross(u, v) * 2.0f;
  return v + t * q.w + cross(u, t);
}
inline V3 qRotateInv(const Quat& q, const V3& v) {  // mondo -> modulo
  Quat c{q.w, -q.x, -q.y, -q.z};
  return qRotate(c, v);
}

// ---------------- Fusione Mahony 6 assi ----------------
class Mahony {
 public:
  Quat q;
  float kpStill = 1.0f, kpMoving = 0.3f;

  // Allinea subito il quaternione alla gravità (all'avvio)
  void initFromAccel(const V3& accUp) {
    V3 a = normalize(accUp);
    // rotazione minima che porta a (modulo) su (0,0,1) (mondo)
    V3 z(0, 0, 1);
    float d = dot(a, z);
    if (d < -0.9999f) { q = {0, 1, 0, 0}; return; }
    V3 c = cross(a, z);
    q = {1 + d, c.x, c.y, c.z};
    normQ();
  }

  // gyro in rad/s (bias già tolto), acc in g (vettore "alto"), dt in s
  void update(V3 gyro, const V3& acc, float dt, bool still) {
    float an = norm(acc);
    float w = clampf(1.0f - fabsf(an - 1.0f) / 0.15f, 0.f, 1.f);
    if (an > 1e-3f && w > 0) {
      V3 a = acc * (1.0f / an);
      V3 v = qRotateInv(q, V3(0, 0, 1));  // "alto" stimato nel modulo
      V3 e = cross(a, v);
      float kp = (still ? kpStill : kpMoving) * w;
      gyro = gyro + e * kp;
    }
    // q_dot = 0.5 q ⊗ (0, gyro)
    float hw = 0.5f * dt;
    Quat r;
    r.w = q.w + hw * (-q.x * gyro.x - q.y * gyro.y - q.z * gyro.z);
    r.x = q.x + hw * (q.w * gyro.x + q.y * gyro.z - q.z * gyro.y);
    r.y = q.y + hw * (q.w * gyro.y - q.x * gyro.z + q.z * gyro.x);
    r.z = q.z + hw * (q.w * gyro.z + q.x * gyro.y - q.y * gyro.x);
    q = r;
    normQ();
  }

  V3 upInDevice() const { return qRotateInv(q, V3(0, 0, 1)); }
  V3 toWorld(const V3& v) const { return qRotate(q, v); }
  V3 toDevice(const V3& v) const { return qRotateInv(q, v); }

 private:
  void normQ() {
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    q.w /= n; q.x /= n; q.y /= n; q.z /= n;
  }
};

// ---------------- Guida ----------------
struct GuideOut {
  float ex = 0, ey = 0;   // gradi, componenti sullo schermo (destra, alto)
  float total = 0;        // gradi
};

// Assi dello schermo (nel sistema del modulo) ortogonali all'asse utensile t
inline void screenBasis(const V3& t, V3& sx, V3& sy) {
  V3 X(1, 0, 0), Y(0, 1, 0), Z(0, 0, 1);
  V3 ax = fabsf(dot(t, X)) < 0.7f ? X : Y;
  V3 ay = fabsf(dot(t, Z)) < 0.7f ? Z : Y;
  if (ax.y == 1 && ay.y == 1) ay = Z;  // utensile lungo X e Z insieme: impossibile, sicurezza
  sx = normalize(ax - t * dot(ax, t));
  V3 tmp = ay - t * dot(ay, t);
  sy = normalize(tmp - sx * dot(tmp, sx));
}

// t: asse utensile, d: direzione obiettivo, entrambi nel sistema del modulo, unitari.
// Il risultato indica verso dove inclinare l'utensile.
inline GuideOut computeGuide(const V3& t, const V3& d) {
  GuideOut o;
  o.total = angleBetween(t, d);
  V3 c = d - t * dot(d, t);
  float cn = norm(c);
  if (cn < 1e-6f) return o;
  V3 sx, sy;
  screenBasis(t, sx, sy);
  c = c * (1.0f / cn);
  o.ex = o.total * dot(c, sx);
  o.ey = o.total * dot(c, sy);
  return o;
}

// Direzione con elevazione elevDeg e stessa direzione orizzontale di tW (mondo)
inline V3 sameHeadingWithElevation(const V3& tW, float elevDeg) {
  V3 h(tW.x, tW.y, 0);
  if (norm(h) < 1e-4f) h = V3(1, 0, 0);
  h = normalize(h);
  float e = elevDeg * DEG2RAD;
  return h * cosf(e) + V3(0, 0, 1) * sinf(e);
}

// Obiettivo relativo a un riferimento dRef (mondo): θv in verticale, θh in orizzontale
inline V3 offsetFromRef(const V3& dRef, float thVdeg, float thHdeg) {
  V3 up(0, 0, 1);
  V3 side = cross(dRef, up);
  if (norm(side) < 1e-4f) side = V3(1, 0, 0);  // riferimento verticale: asse arbitrario
  side = normalize(side);
  V3 d = rotateAxis(dRef, side, thVdeg * DEG2RAD);   // positivo = verso l'alto
  d = rotateAxis(d, up, thHdeg * DEG2RAD);           // positivo = verso sinistra visto da dietro
  return normalize(d);
}

// ---------------- Calibrazione accelerometro (Gauss-Newton) ----------------
// m: n misure medie (n>=6). Trova off[3], sc[3] tali che |(m-off)/sc| = 1.
// Ritorna residuo RMS in g, oppure -1 se non converge.
inline float solveAccelCal(const V3* m, int n, float off[3], float sc[3]) {
  // stima iniziale min/max
  for (int i = 0; i < 3; i++) {
    float mn = 9, mx = -9;
    for (int k = 0; k < n; k++) { mn = fminf(mn, m[k][i]); mx = fmaxf(mx, m[k][i]); }
    off[i] = 0.5f * (mx + mn);
    sc[i] = 0.5f * (mx - mn);
    if (sc[i] < 0.5f) sc[i] = 1.0f;
  }
  float rms = -1;
  for (int it = 0; it < 20; it++) {
    double A[6][7] = {};
    double ss = 0;
    for (int k = 0; k < n; k++) {
      double u[3], J[6];
      double r = -1;
      for (int i = 0; i < 3; i++) { u[i] = (m[k][i] - off[i]) / sc[i]; r += u[i] * u[i]; }
      for (int i = 0; i < 3; i++) {
        J[i] = -2 * u[i] / sc[i];
        J[3 + i] = -2 * u[i] * u[i] / sc[i];
      }
      for (int a = 0; a < 6; a++) {
        for (int b = 0; b < 6; b++) A[a][b] += J[a] * J[b];
        A[a][6] -= J[a] * r;
      }
      ss += r * r;
    }
    rms = (float)sqrt(ss / n) * 0.5f;  // |u|^2-1 ≈ 2·errore
    // eliminazione di Gauss con pivot parziale
    for (int c = 0; c < 6; c++) {
      int p = c;
      for (int r2 = c + 1; r2 < 6; r2++) if (fabs(A[r2][c]) > fabs(A[p][c])) p = r2;
      if (fabs(A[p][c]) < 1e-12) return -1;
      if (p != c) for (int j = 0; j < 7; j++) { double t = A[c][j]; A[c][j] = A[p][j]; A[p][j] = t; }
      for (int r2 = 0; r2 < 6; r2++) {
        if (r2 == c) continue;
        double f = A[r2][c] / A[c][c];
        for (int j = c; j < 7; j++) A[r2][j] -= f * A[c][j];
      }
    }
    double maxStep = 0;
    for (int i = 0; i < 3; i++) {
      double dOff = A[i][6] / A[i][i], dSc = A[3 + i][6] / A[3 + i][3 + i];
      off[i] += (float)dOff;
      sc[i] += (float)dSc;
      maxStep = fmax(maxStep, fmax(fabs(dOff), fabs(dSc)));
    }
    if (maxStep < 1e-7) break;
  }
  return rms;
}
