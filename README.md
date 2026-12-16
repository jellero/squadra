# SQUADRA

Modulo open hardware di guida angolare per elettroutensili: si aggancia a un trapano o avvitatore
e guida l'operatore a forare **dritto**, **in squadra a una superficie** o a un **angolo impostato**,
con display OLED monocromatico 128×64, 3 tasti, vibrazione e Bluetooth LE.

- **MCU:** ESP32-C3 · **IMU:** LSM6DSO / LSM6DS3TR-C · **Display:** OLED 1,3" SH1106 I²C
- **Batteria:** LiPo 500 mAh, ricarica USB-C · **Involucro:** 48 × 40 × 16 mm, aggancio magnetico

> ⚠️ Stato: progetto iniziale. Il firmware **non è ancora stato compilato né provato su hardware**;
> la matematica (fusione sensori, guida, calibrazioni) è verificata numericamente.

## Contenuto

| Percorso | Contenuto |
|---|---|
| [`PROGETTO.md`](PROGETTO.md) | documento di progetto completo |
| [`hardware/SCHEMA.md`](hardware/SCHEMA.md) | schema elettrico per blocchi, pinout, regole PCB |
| [`hardware/BOM.csv`](hardware/BOM.csv) | distinta base con costi indicativi |
| [`firmware/`](firmware/) | progetto PlatformIO (Arduino, ESP32-C3) |
| [`meccanica/squadra.scad`](meccanica/squadra.scad) | involucro e supporti parametrici (OpenSCAD) |
| [`strumenti/verifica_matematica.py`](strumenti/verifica_matematica.py) | test numerici (`python verifica_matematica.py`, richiede numpy) |

## Avvio rapido

```
cd firmware
pio run -t upload
pio device monitor
```

Poi, sul dispositivo: **Cal. sensore** (6 facce) e **Cal. utensile** sul proprio trapano.
Dettagli nella sezione 12 di [`PROGETTO.md`](PROGETTO.md).

## Licenza

- **Hardware e documentazione** (`hardware/`, `meccanica/`, `PROGETTO.md`):
  [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt)
- **Software** (`firmware/`, `strumenti/`): [MIT](LICENSES/MIT.txt)

Vedi [`LICENSE`](LICENSE).
