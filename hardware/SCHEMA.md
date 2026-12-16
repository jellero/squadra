# SQUADRA — Schema elettrico per blocchi

Netlist pensata per essere ridisegnata in KiCad 8 così com'è. Riferimenti tra parentesi = BOM.
Tutti i condensatori sono X7R/X5R 0402 salvo dove indicato.

## 1. Ingresso USB-C e protezione

```
J1 USB-C 16 pin (solo USB 2.0)
  VBUS  ── F1 (fusibile PTC 0,5 A) ── VBUS_P ── C1 4,7µF ── GND
  CC1   ── R1 5,1k ── GND          (dispositivo "sink" 5 V)
  CC2   ── R2 5,1k ── GND
  D+    ── U1 USBLC6-2SC6 ── USB_DP ── R3 0Ω ── ESP GPIO19
  D−    ── U1             ── USB_DN ── R4 0Ω ── ESP GPIO18
  SHIELD── R5 1M ∥ C2 4,7nF ── GND
U1: VBUS su pin 5, GND su pin 2
```

## 2. Carica LiPo

```
U2 MCP73831T-2ACI/OT (4,20 V)
  VDD   ← VBUS_P,  C3 4,7µF a GND
  VBAT  → BAT+,    C4 4,7µF a GND
  PROG  ── R6 4,02k ── GND       (I_carica = 1000/R = 250 mA → 0,5C per 500 mAh)
  STAT  ── R7 100k ── 3V3  e ── CHRG (ESP GPIO20)   basso = in carica
         └─ (opz.) LED rosso + R 1k verso VBUS_P per spia di carica a modulo spento
J2 connettore batteria JST-SH 2 pin (o saldatura diretta) : BAT+ / GND
   La batteria DEVE avere il circuito di protezione (PCM) integrato.
NTC: MCP73831 non lo gestisce; se serve carica sicura sotto 0 °C usare BQ25171 o BQ24074.
```

## 3. Alimentazione 3,3 V e misura batteria

```
SW1 (opzionale) interruttore di trasporto a slitta tra BAT+ e VSYS (spedizione/stoccaggio)
VSYS = BAT+

U3 RT9080-33GJ5 (SOT-23-5)
  VIN, EN ← VSYS,   C5 1µF
  VOUT    → 3V3,    C6 10µF + C7 100nF
Nota: sotto ~3,45 V di batteria la 3V3 scende proporzionalmente; l'ESP32-C3 funziona fino a 3,0 V,
il firmware spegne il modulo a VBAT < 3,45 V.

Partitore VBAT:  VSYS ── R8 470k ── VBAT_ADC ── R9 470k ── GND,  C8 100nF da VBAT_ADC a GND
                 VBAT_ADC → ESP GPIO0 (ADC1_CH0)
Consumo del partitore: 4,2 V / 940k = 4,5 µA (accettabile; per eliminarlo usare un P-MOS di sezionamento).
```

## 4. Microcontrollore

```
U4 ESP32-C3-MINI-1-N4 (antenna su PCB: tenere 15 mm di area senza rame sotto e attorno)
  3V3  ← 3V3,  C9 10µF + C10 100nF vicini al pin
  EN   ── R10 10k ── 3V3,  C11 1µF a GND  (ritardo di reset)
  GPIO9 ── tasto SW_BOOT a GND (solo programmazione/fabbrica), pull-up interno
  GPIO8 ── R11 10k ── 3V3 (strapping)
  GPIO2 ── R12 10k ── 3V3 (strapping)
  GPIO18/19 ← USB_DN/USB_DP
```

## 5. Bus I²C, sensore e display

```
I2C_SDA = GPIO6,  I2C_SCL = GPIO7,  R13/R14 4,7k pull-up a 3V3

U5 LSM6DSOTR (LGA-14)
  VDD, VDDIO ← 3V3, C12 100nF + C13 1µF
  SDO/SA0 ── GND             → indirizzo 0x6A
  CS      ── 3V3             → modalità I²C
  SDx, SCx── GND             (interfaccia ausiliaria non usata)
  INT1, INT2  non collegati (il firmware fa polling); vedere il datasheet sul livello di INT1
              all'accensione per l'abilitazione I3C
  Posizionamento: lontano dal motorino, dal connettore USB e dal bordo della scheda;
  NIENTE piste o vias sotto il package; centrare il sensore il più possibile nell'involucro.

DS1 OLED 1,3" 128×64 SH1106, versione con FPC I²C (30 pin) oppure modulo 4 pin per il prototipo
  Con pannello nudo servono i componenti della pompa di carica (vedi datasheet del pannello:
  tipicamente 2× 1µF per C1P/C1N–C2P/C2N, 2,2µF su VCOMH, 4,7µF su VCC, IREF 910k/390k a GND).
  RES# ── R15 10k ── 3V3 e C14 100nF a GND (reset RC all'accensione)
  Indirizzo I²C 0x3C
```

## 6. Interfaccia utente

```
SW2 OK   : GPIO3 ── R16 100k ── 3V3,  C15 10nF a GND,  tasto verso GND
SW3 SU   : GPIO4 ── R17 100k ── 3V3,  C16 10nF a GND
SW4 GIÙ  : GPIO5 ── R18 100k ── 3V3,  C17 10nF a GND
(GPIO3..5 sono gli unici, con 0..2, che risvegliano dal deep sleep sull'ESP32-C3.)

Vibrazione: GPIO10 ── R19 100Ω ── gate Q1 AO3400A;  R20 100k gate→GND
            VSYS ── M1 motorino 10×2,7 mm 3 V ── drain Q1;  D1 BAT54 in antiparallelo al motorino
            C18 10µF vicino al motorino

Cicalino:  GPIO1 ── R21 100Ω ── BZ1 piezo SMD (es. CMT-8504) ── GND
```

## 7. Connettore di servizio (retro, pad pogo)

```
TP1 3V3   TP2 GND   TP3 SDA   TP4 SCL   (accessori futuri o attrezzatura di collaudo)
TP5 BOOT (GPIO9)    TP6 EN
```

## 8. Prototipo su breadboard (senza PCB)

| Modulo | Collegamento |
|---|---|
| ESP32-C3 SuperMini | alimentata dal pin 5V (o 3V3) |
| Modulo LSM6DSO / LSM6DS3TR-C (es. GY-LSM6DS3) | VCC→3V3, GND, SDA→6, SCL→7, SA0→GND |
| OLED 1,3" SH1106 I²C 4 pin | VCC→3V3, GND, SDA→6, SCL→7 |
| 3 tasti | tra GPIO3/4/5 e GND (pull-up interni attivi nel firmware) |
| TP4056 con protezione + LiPo | OUT+ → pin 5V della SuperMini (passa dal suo LDO), CHRG → GPIO20 |
| Partitore 2×100k | da OUT+ a GPIO0 |
| Motorino | GPIO10 → resistenza 1k → base 2N2222 (o gate MOSFET logic-level), motorino tra 3V3 e collettore, diodo in parallelo |

## 9. Regole per il PCB

- 4 strati: Segnali / GND pieno / 3V3+VSYS / Segnali. Dimensione 36 × 30 mm, 0,8 mm di spessore.
- Antenna dell'ESP32-C3-MINI-1 sul bordo, con l'area di esclusione del datasheet; involucro in plastica
  sopra l'antenna (niente alluminio in quella zona).
- IMU vicino al baricentro, con 4 fori di fissaggio della scheda attorno a essa: le flessioni del PCB
  causano errori di offset.
- Il motorino è sul guscio, collegato con molle/fili, non saldato vicino all'IMU.
- Coppia differenziale USB 90 Ω, corta; ESD subito dietro il connettore.
- Punto di test su ogni alimentazione per il collaudo di fine linea.
