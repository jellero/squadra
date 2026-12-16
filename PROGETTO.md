# SQUADRA — Modulo di guida angolare per elettroutensili

Progetto completo (hardware, firmware, meccanica, produzione) di un modulo che si aggancia
a un trapano/avvitatore esistente e guida l'operatore a forare **dritto**, **in squadra a una
superficie** o a un **angolo impostato**, con display **OLED monocromatico 128×64**.

> Nome di lavoro "SQUADRA". Il progetto è originale: non riusa nomi, grafica, firmware o
> meccanica di prodotti esistenti. Prima di commercializzarlo fate una ricerca brevetti
> (freedom-to-operate) sul tema "inclinometro montato su utensile": l'idea generale è nota da
> anni, ma alcune soluzioni specifiche (es. il metodo di calibrazione o l'aggancio) potrebbero
> essere coperte.

Struttura della cartella:

| Percorso | Contenuto |
|---|---|
| `PROGETTO.md` | questo documento |
| `hardware/BOM.csv` | distinta base con alternative e costi indicativi |
| `hardware/SCHEMA.md` | schema elettrico per blocchi (netlist), pinout, regole PCB |
| `firmware/` | progetto PlatformIO (ESP32-C3, Arduino) |
| `meccanica/squadra.scad` | involucro, dock magnetico e supporti in OpenSCAD (parametrico) |
| `strumenti/verifica_matematica.py` | test numerici della fusione sensori, guida e calibrazioni |

---

## 1. Requisiti

### Funzionali
| # | Funzione | Descrizione |
|---|---|---|
| F1 | Fora dritto | Guida a piombo (pavimento/soffitto) su 2 assi; in orizzontale guida l'inclinazione e, con un tasto, blocca anche la direzione laterale |
| F2 | Riferimento superficie | Si "legge" una superficie qualsiasi (appoggiando il modulo o allineando l'utensile) e si guida in squadra a essa |
| F3 | Angolo personalizzato | Angolo verticale −90…+90° e laterale −90…+90° (il laterale solo con riferimento), passo 1° |
| F4 | Livella digitale | Bolla 2 assi in piano, angolo singolo in costa, zero relativo |
| F5 | Orologio | Ora locale, impostabile da tasti o via Bluetooth |
| F6 | Calibrazione utensile | Trova l'asse della punta rispetto al modulo (metodo "mandrino" o "batteria"); 3 profili salvati |
| F7 | Calibrazione sensore | Offset e guadagni dell'accelerometro con 6 pose libere (non serve una squadra di riferimento) |
| F8 | Feedback | Vibrazione (principale, il cantiere è rumoroso) + cicalino opzionale quando si entra in tolleranza |
| F9 | Bluetooth LE | Invio angoli in tempo reale, impostazione target/ora, base per accessori futuri |
| F10 | Montaggi | Su utensile (supporto universale con la vite della clip da cintura), da polso, su superficie metallica (magneti), libero |

### Non funzionali (obiettivi)
| Parametro | Obiettivo |
|---|---|
| Precisione statica (livella) | ±0,1° dopo calibrazione sensore, 15–30 °C |
| Precisione dinamica (in foratura) | ±0,3–0,5° con utensile calibrato |
| Autonomia | ≥ 16 h d'uso, ≥ 1 anno in standby |
| Ricarica | USB-C 5 V, 0→100 % in < 2,5 h |
| Protezione | IP54 (polvere e spruzzi), caduta 1,5 m su cemento |
| Dimensioni | ≈ 48 × 40 × 16 mm, < 45 g |
| Display | OLED 1,3" 128×64 monocromatico, leggibile al sole (contrasto regolabile) |

---

## 2. Architettura

```
            USB-C ──┬── ESD ── D+/D− ──────────────┐
                    │                               │ (USB nativo: flash + seriale)
                    └── VBUS ── Caricatore LiPo ── LiPo 1S 500 mAh
                                     │ CHRG            │
                                     ▼                 ├── Partitore 470k/470k ─► ADC (VBAT)
                                                       ▼
                                              LDO 3,3 V (Iq 2 µA)
                                                       │ 3V3
        ┌──────────────────────────────────────────────┼─────────────────────────┐
        │                     ESP32-C3 (RISC-V 160 MHz, BLE 5)                    │
        │   I²C 400 kHz ──┬── IMU 6 assi (LSM6DSO/LSM6DS3TR-C)                     │
        │                 └── OLED 1,3" 128×64 (SH1106)                           │
        │   GPIO ── 3 tasti (OK/SU/GIÙ, OK = risveglio)                           │
        │   GPIO ── MOSFET ── motorino vibrazione   GPIO ── cicalino piezo         │
        └──────────────────────────────────────────────────────────────────────────┘
```

Un solo bus I²C, un solo microcontrollore, nessun sistema operativo esterno: il firmware è
un ciclo a 208 Hz per sensore e fusione, con display a 25 Hz e BLE gestito da NimBLE.

---

## 3. Scelta dei componenti

| Blocco | Scelta | Perché | Alternative |
|---|---|---|---|
| MCU | **ESP32-C3-MINI-1** (prototipo: scheda "ESP32-C3 SuperMini") | BLE 5.0 integrato, USB nativo (niente chip USB-seriale), deep sleep ~5 µA, costo basso, modulo pre-certificato radio | nRF52832/nRF52840 (consumi minori, ma toolchain più complessa); ESP32-S3 se in futuro serve display a colori |
| IMU | **ST LSM6DSO** (oppure LSM6DS3TR-C, stessi registri base) | rumore accelerometro ~70 µg/√Hz, giroscopio stabile, 0,55 mA in alte prestazioni, power-down 3 µA | TDK ICM-42688-P (meno rumore, costo più alto), Bosch BMI270. Evitare MPU-6050: rumoroso e fuori produzione |
| Display | **OLED 1,3" 128×64 SH1106, I²C** | monocromatico, altissimo contrasto, nessuna retroilluminazione (fondo nero = consumo basso), ampio angolo di visione | SSD1306 0,96" (più piccolo), SSD1309 1,54" (più grande), SSD1327 1,5" 128×128 a 16 grigi |
| Batteria | LiPo **502535 / 503035, 400–500 mAh** con PCM | entra nell'involucro, 16+ h | 2× più piccola se si accetta meno autonomia |
| Caricatore | **MCP73831** (PCB) / TP4056 (prototipo) a 250 mA | semplice, uscita stato di carica | BQ24074 con power-path se si vuole usare il modulo mentre carica a batteria scarica |
| Regolatore | **RT9080-33** (LDO 600 mA, Iq 2 µA) | da LiPo 3,4–4,2 V a 3,3 V con caduta ~0,3 V; Iq minimo per lo standby | ME6211C33 (Iq 40 µA: peggiora lo standby), TPS63802 buck-boost se si vuole sfruttare la batteria sotto 3,5 V |
| Feedback | motorino a moneta 10 mm 3 V + piezo SMD | la vibrazione si sente anche coi tappi | solo vibrazione per ridurre costi |
| Tasti | 3 tasti laterali tattili con guarnizione (es. TS-1187A o Panasonic EVP-AA) | si usano coi guanti; niente touchscreen (polvere, guanti, costo) | encoder rotativo |
| Fissaggio | 4 magneti N52 Ø8×2 mm + 2 perni di centraggio | aggancio ripetibile al supporto (la calibrazione resta valida) e uso su superfici metalliche | baionetta meccanica |

**Perché OLED monocromatico invece del touchscreen a colori:** consumo 3–5 volte inferiore, leggibilità
migliore al sole, nessun problema con guanti e polvere, firmware più semplice e componente da ~2 €.
La guida è un mirino con un punto: non serve il colore.

---

## 4. Elettronica

Lo schema completo per blocchi, i valori dei componenti e le regole di sbroglio sono in
[`hardware/SCHEMA.md`](hardware/SCHEMA.md). Pinout riassunto (ESP32-C3):

| GPIO | Funzione | Note |
|---|---|---|
| 0 | VBAT (ADC1_CH0) | partitore 470k/470k + 100 nF |
| 1 | Cicalino piezo | PWM |
| 2 | — | pin di strapping: pull-up 10k, non usare |
| 3 | Tasto OK | pull-up esterno 100k; risveglio dal deep sleep |
| 4 | Tasto SU | pull-up esterno 100k |
| 5 | Tasto GIÙ | pull-up esterno 100k |
| 6 | I²C SDA | pull-up 4,7k |
| 7 | I²C SCL | pull-up 4,7k |
| 8 | — | strapping (LED sulla SuperMini) |
| 9 | BOOT | strapping, tasto di programmazione sul PCB |
| 10 | Motorino vibrazione | via MOSFET AO3400 + diodo |
| 18/19 | USB D−/D+ | USB nativo |
| 20 | CHRG del caricatore | open-drain, basso = in carica, pull-up 100k |

### Budget energetico (batteria 500 mAh)

| Stato | Consumo medio | Note |
|---|---|---|
| ESP32-C3 attivo a 80 MHz (firmware attuale, senza light sleep) | 18–22 mA | |
| ESP32-C3 con light sleep automatico tra i campioni (sviluppo futuro) | 8–12 mA | richiede `CONFIG_PM_ENABLE` (build ESP-IDF) |
| BLE advertising 1 s / connesso | +0,5 / +3 mA | |
| OLED, interfaccia tipica (~15 % pixel accesi) | 5–8 mA | dipende dal contrasto; ridotto dopo 30 s di inattività |
| IMU in alte prestazioni | 0,6 mA | |
| Motorino (impulsi brevi) | < 1 mA medio | 70 mA per 80 ms |
| **Totale in uso** | **≈ 25–30 mA → 16–20 h** con il firmware attuale; **≈ 15–20 mA → 25–33 h** col light sleep | da misurare sul prototipo |
| Spento (deep sleep) | ≈ 25 µA | MCU 5 + LDO 2 + IMU 3 + OLED 10 + partitore 4 |
| **Standby** | **≈ 2 anni** (autoscarica della LiPo esclusa) | |

---

## 5. Precisione: da dove vengono gli errori

| Sorgente | Entità tipica | Come si riduce |
|---|---|---|
| Offset accelerometro (di fabbrica) | ±20–40 mg → fino a ±2° | **calibrazione a 6 pose** (F7) → residuo < 1 mg (0,06°) |
| Deriva termica dell'offset | ~0,1 mg/°C → 0,06° per 10 °C | ricalibrare se si lavora molto lontano dalla temperatura di calibrazione |
| Rumore | 70 µg/√Hz | filtro della fusione (~1 s in statico) → < 0,02° |
| Montaggio del modulo sull'utensile | 1–5° | **calibrazione utensile** (F6): misura l'asse reale della punta |
| Ripetibilità dell'aggancio magnetico | 0,05–0,2° | perni di centraggio e magneti che tirano sempre nello stesso verso |
| Accelerazioni durante la foratura | grandi e impulsive | fusione con giroscopio, guadagno dell'accelerometro ridotto quando |a| ≠ 1 g, fondo scala ±4 g per non saturare |
| Deriva della direzione laterale (solo giroscopio) | 0,5–2°/min dopo stima bias | bias stimato a ogni pausa; avviso dopo 2 minuti dal riferimento |
| Flessione della punta nel materiale | non misurabile | limite fisico: il modulo guida l'utensile, non la punta |

**Limite fisico importante:** con solo accelerometro e giroscopio, la gravità dà inclinazione
assoluta ma **non la direzione orizzontale**. Per un foro orizzontale "in squadra al muro" la
direzione laterale si ottiene solo come riferimento relativo (si cattura e poi la si mantiene col
giroscopio). Il firmware lo dice esplicitamente sullo schermo (asse "H --" finché non si blocca il riferimento).
Il magnetometro non aiuta: il motore del trapano lo rende inservibile.

---

## 6. Algoritmi

### 6.1 Sistemi di riferimento
- **Modulo (D):** X verso destra dello schermo, Y verso l'alto dello schermo, Z uscente dal vetro.
- **Mondo (W):** Z verso l'alto (opposto alla gravità); la direzione orizzontale è arbitraria
  (fissata all'accensione, poi solo relativa).
- L'accelerometro a riposo misura il vettore **"alto"** nel sistema del modulo.

### 6.2 Fusione sensori
Filtro di Mahony 6 assi a 208 Hz (quaternione modulo→mondo):
- correzione proporzionale verso la gravità con guadagno Kp = 1,0 a riposo e 0,3 in movimento;
- peso dell'accelerometro `w = clamp(1 − ||a|−1 g| / 0,15 g, 0, 1)`: durante gli urti del trapano
  conta solo il giroscopio;
- **bias del giroscopio** stimato automaticamente quando il modulo resta fermo ≥ 1,5 s
  (|ω| < 1,5 °/s e ||a| − 1| < 0,02 g).

### 6.3 Asse dell'utensile `t` (calibrazione F6)
`t` è il versore della punta espresso nel sistema del modulo.
1. **Supporto dedicato:** `t = (0, 1, 0)` per costruzione (il supporto tiene l'asse Y del modulo parallelo alla punta).
2. **Metodo mandrino (consigliato, preciso):** senza punta, si appoggia il trapano in piedi sulla
   faccia del mandrino (l'asse è perpendicolare al piano), si legge l'"alto" `g1`; si ruota il trapano
   di ~180° attorno al proprio asse e si legge `g2`. `t = −normalize(g1 + g2)`.
   La media annulla l'eventuale pendenza del tavolo (verificato in `strumenti/verifica_matematica.py`).
3. **Metodo batteria (rapido, meno preciso):** in piedi sulla batteria (`t ⟂ g1`), poi sdraiato su un
   fianco (`t ⟂ g2`), poi punta verso il basso solo per il segno: `t = ±normalize(g1 × g2)`.

### 6.4 Guida
Ogni modalità produce una **direzione obiettivo** `d` (nel mondo). Ogni ciclo:
`t_W = R(q)·t`; l'errore angolare è `acos(t_W·d)`; la sua direzione viene proiettata su due assi
dello schermo ricavati dagli assi del modulo meno allineati con `t` (così il punto si muove "come
l'utensile", qualunque sia il montaggio). Il punto sul mirino indica **dove inclinare l'utensile**.

| Modalità | Direzione obiettivo `d` |
|---|---|
| Fora dritto, utensile verso il basso/alto (\|elevazione\| > 45°) | `∓alto` → guida completa 2 assi |
| Fora dritto, orizzontale | stessa direzione orizzontale dell'utensile con elevazione 0 → guida solo verticale; **OK** blocca anche la laterale |
| Riferimento superficie | (a) modulo appoggiato col retro sulla superficie: `d = R(q)·(−Z)`; (b) utensile allineato a mano: `d = R(q)·t` |
| Angolo | rispetto alla gravità: elevazione θv; rispetto al riferimento: rotazione di θv in verticale e θh in orizzontale |

Tolleranza selezionabile 0,2 / 0,5 / 1 / 2°: entrando in tolleranza il centro del mirino si riempie
e parte un impulso di vibrazione (isteresi del 30 % per non "ronzare" al bordo).

### 6.5 Calibrazione dell'accelerometro (F7)
Il modulo viene appoggiato su 6 facce (anche non perfettamente squadrate). Per ogni posa ferma si
media 1 s di letture. Si risolvono offset `o` e guadagni `s` per ogni asse imponendo
`Σ((m−o)/s)² = 1` su tutte le pose (Gauss-Newton, 6 incognite). Il residuo viene mostrato: se
> 2 mg si chiede di ripetere.

---

## 7. Interfaccia (128×64, 3 tasti)

| Tasto | Pressione breve | Pressione lunga (0,7 s) |
|---|---|---|
| SU / GIÙ | scorre / cambia valore | ripetizione veloce |
| OK | conferma / cattura riferimento / blocca direzione | indietro al menu; dal menu, 3 s = spegni |

Menu: **Fora dritto · Rif. superficie · Angolo · Livella · Orologio · Cal. utensile · Cal. sensore · Impostazioni · Info · Spegni**

Schermata di guida:
```
┌────────────────────────────────────────────────┐
│      ·  ·  ·          │ DRITTO       ▮▮▮▯      │
│   ·    ┼     ·        │                       │
│  ·  ( ─┼─ )   ·  ●    │   1.4°                │
│   ·    ┼     ·        │ V +1.2  H -0.7        │
│      ·  ·  ·          │ OK=blocca   tol 0.5   │
└────────────────────────────────────────────────┘
   mirino 64×64: scala non lineare (fine vicino a 0°, fino a ~15° al bordo)
```

---

## 8. Bluetooth LE (servizio "SQUADRA")

UUID servizio `5a2d0001-7b1c-4c55-9a51-53515541f001`.

| Caratteristica | UUID | Proprietà | Formato (little-endian) |
|---|---|---|---|
| Angoli | `…0002…` | Read, Notify (25 Hz) | `uint8 modo, uint8 flag(bit0 in tolleranza, bit1 laterale guidata), int16 errV×100, int16 errH×100, int16 errTot×100, uint8 batteria%` |
| Comando | `…0003…` | Write | `0x01 + uint32 epoch UTC` imposta ora · `0x02 + int16 θv×10 + int16 θh×10` imposta angolo · `0x03` cattura riferimento dall'utensile · `0x04` trova (vibra) |

Gli UUID completi sono in `firmware/src/ble_link.cpp`. Gli accessori futuri (laser, coppia, ecc.)
potranno essere periferiche BLE separate a cui il modulo si collega come central, oppure
schede sul connettore pogo di servizio (I²C + 3V3 + GND) previsto sul retro.

---

## 9. Meccanica

File parametrico: [`meccanica/squadra.scad`](meccanica/squadra.scad) (scegliere il pezzo con la variabile `PEZZO`).

- **Guscio** 48 × 40 × 16 mm in PC/ABS (stampaggio) o PA12 (MJF per i prototipi), raggi 4 mm,
  paraurti in TPU sovrastampato o calzato sugli spigoli (caduta 1,5 m).
- **Finestra** 1,1 mm in vetro chimicamente temprato (o PMMA per il prototipo) incollata con
  biadesivo 3M VHB in battuta.
- **Tenuta IP54:** guarnizione O-ring Ø1 mm tra coperchio e guscio; tasti con membrana in silicone;
  USB-C con connettore a tenuta (es. IP67 mid-mount) o tappo in silicone.
- **Retro:** 4 sedi per magneti Ø8×2 + 2 fori per perni Ø3 di centraggio (asimmetrici: il modulo
  si aggancia in un solo verso) + 3 pad pogo di servizio.
- **Supporti** (stessa piastra di aggancio):
  - *Universale utensile:* staffa a L con asola per la vite della clip da cintura (tipicamente M4–M5:
    misurare il proprio utensile) e appoggio regolabile; l'asola permette di allineare a occhio, poi
    la calibrazione utensile corregge l'errore residuo.
  - *Polso:* piastra con anse per cinturino standard 22 mm.
  - *Superficie:* piastra con 4 magneti aggiuntivi su lamiera di ritorno, per lavorare su superfici in acciaio.
  - *Specifico per modello:* stessa piastra con la sagoma dell'utensile ricavata da una scansione
    3D o da misure — **da progettare modello per modello**, non incluso.

---

## 10. Produzione, collaudo, certificazioni

**Collaudo di fine linea (con un'attrezzatura dedicata):**
1. Programmazione via USB (esptool), lettura MAC e numero di serie.
2. Test corrente in deep sleep (< 40 µA) e in uso.
3. Calibrazione accelerometro automatica su un **cubo di calibrazione** motorizzato o manuale a 6 facce.
4. Verifica su piano di riferimento a 0° e su un blocco a 45° (errore < 0,1°).
5. Test tasti, display (pattern), vibrazione, BLE RSSI.

**Certificazioni (UE/USA/Canada):** CE (direttiva RED 2014/53/UE: EN 300 328, EN 301 489-1/-17,
EN 62368-1, EN 62311), RoHS, WEEE, marcatura e direttiva batterie (Reg. UE 2023/1542);
FCC Part 15 + ISED (il modulo ESP32-C3-MINI-1 è pre-certificato, resta da fare la verifica come
dispositivo finale); **UN38.3** e MSDS per spedire la LiPo.

**Costo indicativo BOM a 1000 pezzi:** ≈ 15–19 € (dettaglio in `hardware/BOM.csv`), più
involucro stampato (stampi ≈ 8–15 k€), assemblaggio, collaudo e imballo.

---

## 11. Piano di sviluppo

| Fase | Contenuto | Uscita |
|---|---|---|
| 0. Prototipo su breadboard | SuperMini + modulo LSM6DSO + OLED SH1106 + 3 tasti + TP4056 | firmware di questa cartella funzionante, misura precisione reale |
| 1. Prototipo meccanico | guscio e supporti stampati in 3D (`squadra.scad`) | prove sul trapano, ergonomia, ripetibilità aggancio |
| 2. PCB v1 | scheda 4 strati 36 × 30 mm con ESP32-C3-MINI-1 | misura consumi, prove radio |
| 3. Pre-serie (20–50 pz) | stampaggio rapido, collaudo, prove caduta e IP54 | test con utenti sul cantiere |
| 4. Certificazione e serie | laboratorio accreditato, stampi definitivi | prodotto |

## 12. Avvio rapido del firmware

1. Installare VS Code + estensione PlatformIO (oppure `pip install platformio`).
2. Collegare la ESP32-C3 SuperMini via USB-C; dalla cartella `firmware`: `pio run -t upload`, poi `pio device monitor`.
3. Al primo avvio: **Cal. sensore** (6 facce), poi **Cal. utensile** sul proprio trapano.
4. Se l'OLED è un SSD1306 0,96" cambiare il costruttore U8g2 in cima a `main.cpp`.
5. Se il chip IMU è montato ruotato sul PCB, adattare `Imu::mapAxes()` in `imu.h` (gli assi devono
   coincidere con quelli del modulo: X destra, Y alto, Z fuori dal vetro).

Convenzione del mirino: il punto indica dove portare la punta (punto in alto = alza la punta,
punto a destra = gira a destra). Il centro si riempie quando si è in tolleranza.

## 13. Rischi principali

| Rischio | Mitigazione |
|---|---|
| Vibrazioni dei trapani a percussione saturano o disturbano l'IMU | fondo scala ±4 g, fusione con rifiuto degli urti, smorzatore in silicone sul supporto |
| Il motore del trapano disturba I²C/display | cavi corti, ferrite su VBAT, filtro RC sui tasti; il modulo non è collegato elettricamente all'utensile |
| Leggibilità OLED al sole | contrasto massimo, finestra antiriflesso; in alternativa display transflettivo (Sharp Memory LCD) |
| Degrado OLED (burn-in) dopo mesi | spegnimento automatico e contrasto ridotto dopo 30 s fermo (già nel firmware); da aggiungere: spostamento del layout di 1 px ogni minuto |
| Aggancio magnetico che si stacca con la percussione | perni di centraggio + magneti N52 da ≥ 1 kg ciascuno + linguetta di sicurezza sul supporto universale |
