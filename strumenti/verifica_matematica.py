"""Verifica numerica della matematica del firmware (porting 1:1 di firmware/src/mathx.h).

Esegue: fusione Mahony (convergenza e rifiuto delle vibrazioni), funzione di guida,
obiettivi angolari, calibrazione utensile (mandrino e batteria) e calibrazione accelerometro.
Uso:  python verifica_matematica.py
"""
import numpy as np

rng = np.random.default_rng(1)
D2R, R2D = np.pi / 180, 180 / np.pi


def nrm(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else np.array([0, 0, 1.0])


def ang(a, b):
    return np.degrees(np.arccos(np.clip(np.dot(a, b), -1, 1)))


# ---- quaternioni (w, x, y, z), q ruota modulo -> mondo ----
def q_rot(q, v):
    u = q[1:]
    t = 2 * np.cross(u, v)
    return v + q[0] * t + np.cross(u, t)


def q_inv_rot(q, v):
    return q_rot(np.array([q[0], -q[1], -q[2], -q[3]]), v)


def q_from_axis(axis, deg):
    a = nrm(np.asarray(axis, float)) * np.sin(deg * D2R / 2)
    return np.array([np.cos(deg * D2R / 2), *a])


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2])


class Mahony:
    def __init__(self):
        self.q = np.array([1.0, 0, 0, 0])

    def init_from_accel(self, a):
        a = nrm(a); z = np.array([0, 0, 1.0]); d = a @ z
        c = np.cross(a, z)
        self.q = nrm4(np.array([1 + d, *c]))

    def update(self, gyro, acc, dt, still, kps=1.0, kpm=0.3):
        an = np.linalg.norm(acc)
        w = np.clip(1 - abs(an - 1) / 0.15, 0, 1)
        if an > 1e-3 and w > 0:
            v = q_inv_rot(self.q, np.array([0, 0, 1.0]))
            e = np.cross(acc / an, v)
            gyro = gyro + e * (kps if still else kpm) * w
        q = self.q; hw = 0.5 * dt; g = gyro
        r = np.array([q[0] + hw * (-q[1]*g[0] - q[2]*g[1] - q[3]*g[2]),
                      q[1] + hw * (q[0]*g[0] + q[2]*g[2] - q[3]*g[1]),
                      q[2] + hw * (q[0]*g[1] - q[1]*g[2] + q[3]*g[0]),
                      q[3] + hw * (q[0]*g[2] + q[1]*g[1] - q[2]*g[0])])
        self.q = nrm4(r)


def nrm4(q):
    return q / np.linalg.norm(q)


def screen_basis(t):
    X, Y, Z = np.eye(3)
    ax = X if abs(t @ X) < 0.7 else Y
    ay = Z if abs(t @ Z) < 0.7 else Y
    sx = nrm(ax - t * (ax @ t))
    tmp = ay - t * (ay @ t)
    sy = nrm(tmp - sx * (tmp @ sx))
    return sx, sy


def compute_guide(t, d):
    total = ang(t, d)
    c = d - t * (d @ t)
    if np.linalg.norm(c) < 1e-6:
        return 0.0, 0.0, total
    c = nrm(c); sx, sy = screen_basis(t)
    return total * (c @ sx), total * (c @ sy), total


def rot_axis(v, k, a):
    return v * np.cos(a) + np.cross(k, v) * np.sin(a) + k * (k @ v) * (1 - np.cos(a))


def same_heading(tW, elev):
    h = np.array([tW[0], tW[1], 0.0])
    h = nrm(h) if np.linalg.norm(h) > 1e-4 else np.array([1.0, 0, 0])
    return h * np.cos(elev * D2R) + np.array([0, 0, 1.0]) * np.sin(elev * D2R)


def offset_from_ref(d, thv, thh):
    up = np.array([0, 0, 1.0]); side = np.cross(d, up)
    side = nrm(side) if np.linalg.norm(side) > 1e-4 else np.array([1.0, 0, 0])
    d2 = rot_axis(d, side, thv * D2R)
    return nrm(rot_axis(d2, up, thh * D2R))


def solve_accel_cal(m):
    m = np.asarray(m, float)
    off = (m.max(0) + m.min(0)) / 2; sc = (m.max(0) - m.min(0)) / 2
    sc[sc < 0.5] = 1
    for _ in range(20):
        u = (m - off) / sc
        r = (u**2).sum(1) - 1
        J = np.hstack([-2 * u / sc, -2 * u**2 / sc])
        step = np.linalg.solve(J.T @ J, -J.T @ r)
        off += step[:3]; sc += step[3:]
        if np.abs(step).max() < 1e-7:
            break
    u = (m - off) / sc
    return off, sc, np.sqrt(np.mean(((u**2).sum(1) - 1) ** 2)) / 2


results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"[{'OK ' if ok else 'ERR'}] {name}: {detail}")


# 1. Fusione: orientamento casuale, rumore e bias residuo -> converge sulla gravità
UP = np.array([0, 0, 1.0])
q_true = nrm4(rng.normal(size=4))
f = Mahony(); f.init_from_accel(q_inv_rot(q_true, UP) + rng.normal(0, 0.01, 3))
for _ in range(208 * 5):
    a = q_inv_rot(q_true, UP) + rng.normal(0, 0.0007, 3)       # ~70 ug/rtHz a 104 Hz
    gyro = rng.normal(0, 0.05, 3) * D2R
    f.update(gyro, a, 1 / 208, True)
err = ang(q_inv_rot(f.q, UP), q_inv_rot(q_true, UP))
check("Fusione statica", err < 0.05, f"errore di inclinazione {err:.3f}°")

# 2. Fusione in rotazione continua (10 °/s per 6 s) con gyro esatto
q_true = np.array([1.0, 0, 0, 0]); f = Mahony(); w = np.array([0.0, 10.0, 0.0]) * D2R
for _ in range(208 * 6):
    q_true = nrm4(q_mul(q_true, np.array([1, *(w / 208 / 2)])))
    f.update(w, q_inv_rot(q_true, UP), 1 / 208, False)
err = ang(q_inv_rot(f.q, UP), q_inv_rot(q_true, UP))
check("Fusione dinamica", err < 0.1, f"errore dopo 60° di rotazione {err:.3f}°")

# 3. Vibrazioni di foratura: picchi di +/-1,5 g -> peso dell'accelerometro a zero, nessuna deriva
q_true = q_from_axis([1, 0, 0], -80); f = Mahony(); f.q = q_true.copy()
for i in range(208 * 3):
    vib = rng.normal(0, 0.8, 3) if i % 3 == 0 else rng.normal(0, 0.02, 3)
    f.update(rng.normal(0, 0.3, 3) * D2R, q_inv_rot(q_true, UP) + vib, 1 / 208, False)
err = ang(q_inv_rot(f.q, UP), q_inv_rot(q_true, UP))
check("Rifiuto vibrazioni", err < 0.5, f"errore dopo 3 s di vibrazione {err:.3f}°")

# 4. Guida: utensile = Y modulo, montato a piatto (schermo in alto). Utensile inclinato
#    di 3° verso l'alto e 2° a destra rispetto all'obiettivo orizzontale (asse +Y mondo).
t = np.array([0, 1.0, 0])
q_dev = q_mul(q_from_axis([0, 0, 1], -2), q_from_axis([1, 0, 0], 3))  # yaw a destra, poi pitch su
d_world = np.array([0, 1.0, 0])
ex, ey, tot = compute_guide(t, q_inv_rot(q_dev, d_world))
check("Guida: direzione correzione", ex < 0 and ey < 0 and abs(tot - np.hypot(2, 3)) < 0.01,
      f"ex={ex:+.2f} (deve essere ~-2: inclina a sinistra), ey={ey:+.2f} (~-3: abbassa), tot={tot:.2f}")

# 5. Utensile allineato -> errore nullo in qualsiasi montaggio
ok = True
for _ in range(200):
    t = nrm(rng.normal(size=3)); q = nrm4(rng.normal(size=4))
    ok &= compute_guide(t, t)[2] < 1e-3
    ex, ey, tot = compute_guide(t, nrm(t + rng.normal(0, 0.05, 3)))
    ok &= abs(np.hypot(ex, ey) - tot) < 1e-3
check("Guida: coerenza per montaggi casuali", ok, "|(ex,ey)| = errore totale, zero se allineato")

# 6. Obiettivi angolari
d = offset_from_ref(np.array([1.0, 0, 0]), 30, 0)
check("Angolo verticale +30°", abs(np.degrees(np.arcsin(d[2])) - 30) < 1e-4, f"elevazione {np.degrees(np.arcsin(d[2])):.3f}°")
d = offset_from_ref(np.array([1.0, 0, 0]), 0, 45)
check("Angolo laterale +45°", abs(ang(d, [1, 0, 0]) - 45) < 1e-4 and abs(d[2]) < 1e-6, f"d={np.round(d, 4)}")
d = same_heading(np.array([0.6, 0.6, -0.52]), 15)
check("Stessa direzione, elevazione 15°", abs(np.degrees(np.arcsin(d[2])) - 15) < 1e-4, f"d={np.round(d, 4)}")

# 7. Calibrazione "mandrino": tavolo inclinato di 1,5°, modulo montato storto di 4°
t_true = nrm(np.array([0.07, 0.997, -0.03]))
tilt = q_from_axis([1, 0.3, 0], 1.5)                          # inclinazione del tavolo
n_table = q_rot(tilt, UP)                                      # normale del tavolo (mondo)
gs = []
for spin in (0, 180):
    # orientamento del modulo: t_true punta giù lungo -n_table, ruotato di 'spin' attorno ad essa
    z = -n_table
    # costruiamo una rotazione R con R @ t_true = z
    v = np.cross(t_true, z); c = t_true @ z
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    Rm = np.eye(3) + K + K @ K / (1 + c)
    qs = q_from_axis(z, spin)
    R_tot = np.array([q_rot(qs, Rm[:, i]) for i in range(3)]).T
    g_dev = R_tot.T @ UP + rng.normal(0, 0.0003, 3)            # "alto" nel modulo
    gs.append(g_dev)
t_est = -nrm(nrm(gs[0]) + nrm(gs[1]))
naive = -nrm(gs[0])
check("Cal. mandrino (tavolo inclinato 1,5°)", ang(t_est, t_true) < 0.05,
      f"errore {ang(t_est, t_true):.3f}° (una sola posa darebbe {ang(naive, t_true):.2f}°)")

# 8. Calibrazione "batteria": asse orizzontale in due pose, terza posa per il segno
def pose_with_axis_horizontal(t_dev, roll):
    # orientamento casuale in cui t_dev finisce orizzontale nel mondo
    q = q_from_axis([0, 0, 1], rng.uniform(0, 360))
    tw = q_rot(q, t_dev)
    k = nrm(np.cross(tw, UP)); el = np.degrees(np.arcsin(tw[2]))
    q = q_mul(q_from_axis(k, -el), q)                          # porta t in orizzontale
    q = q_mul(q_from_axis(q_rot(q, t_dev), roll), q)           # rollio attorno all'asse
    return q_inv_rot(q, UP)

g1 = pose_with_axis_horizontal(t_true, 0); g2 = pose_with_axis_horizontal(t_true, 90)
g3 = -t_true + rng.normal(0, 0.2, 3)                           # punta verso il basso a occhio
tb = nrm(np.cross(nrm(g1), nrm(g2)))
if tb @ -nrm(g3) < 0:
    tb = -tb
check("Cal. batteria", ang(tb, t_true) < 0.01, f"errore {ang(tb, t_true):.4f}°")

# 9. Calibrazione accelerometro: offset/guadagni reali, 6 pose NON squadrate (fino a 8°)
off_true = np.array([0.031, -0.024, 0.042]); sc_true = np.array([1.012, 0.987, 1.021])
meas = []
for axis in range(3):
    for s in (1, -1):
        g = np.zeros(3); g[axis] = s
        g = q_rot(q_from_axis(rng.normal(size=3), rng.uniform(2, 8)), g)
        meas.append(off_true + sc_true * g + rng.normal(0, 0.0002, 3))
off, sc, res = solve_accel_cal(meas)
# errore d'inclinazione residuo su orientamenti casuali
worst = 0
for _ in range(500):
    g = nrm(rng.normal(size=3)); raw = off_true + sc_true * g
    worst = max(worst, ang(nrm((raw - off) / sc), g))
check("Cal. accelerometro 6 pose storte", worst < 0.05,
      f"residuo {res*1000:.2f} mg, errore angolare max {worst:.3f}° (senza calibrazione: "
      f"{max(ang(nrm(off_true + sc_true * g), g) for g in [nrm(rng.normal(size=3)) for _ in range(500)]):.2f}°)")

print(f"\n{sum(results)}/{len(results)} verifiche superate")
raise SystemExit(0 if all(results) else 1)
