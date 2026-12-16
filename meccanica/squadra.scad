// SQUADRA - involucro e supporti (OpenSCAD, parametrico)
// Unità: mm. Assi come nel firmware: X destra dello schermo, Y alto, Z uscente dal vetro.
// Scegliere il pezzo da esportare in STL:
//   "assieme", "guscio", "coperchio", "piastra", "universale", "polso", "magnetica"
PEZZO = "assieme";

$fn = 48;

// ---------------- parametri principali ----------------
L = 48;        // larghezza (X)
H = 40;        // altezza (Y)
T = 16;        // spessore totale (Z)
R = 4;         // raggio spigoli
PARETE = 1.8;
FONDO = 2.4;   // parete posteriore (con sedi magneti)
COP = 2.0;     // spessore coperchio
GIOCO = 0.15;  // gioco di accoppiamento per stampa 3D

// display OLED 1,3" (vetro del pannello e area attiva)
FIN_W = 31; FIN_H = 16;          // apertura visibile
VETRO_W = 35; VETRO_H = 25; VETRO_T = 1.1;
FIN_OFFSET_Y = 4;                // finestra spostata verso l'alto, tasti sotto

// magneti e centraggio
MAG_D = 8.2; MAG_T = 2.1;
MAG_POS = [[-14, -11], [14, -11], [-14, 11], [14, 11]];
PIN_D = 3.0; PIN_H = 3.5;
PIN_POS = [[-19, 0], [19, 8]];   // asimmetrici: si aggancia in un solo verso

// tasti laterali (lato destro) e USB-C (lato inferiore)
TASTO_D = 4.2;
TASTI_Y = [9, 0, -9];            // SU, OK, GIÙ
TASTO_Z = 9;
USB_W = 9.4; USB_H = 3.6; USB_Z = 7;

// viti del coperchio M1,6
VITI = [[-L/2+4.5, -H/2+4.5], [L/2-4.5, -H/2+4.5], [-L/2+4.5, H/2-4.5], [L/2-4.5, H/2-4.5]];

// ---------------- primitive ----------------
module rbox(l, h, t, r) {
  hull() for (x = [-l/2+r, l/2-r], y = [-h/2+r, h/2-r])
    translate([x, y, 0]) cylinder(r = r, h = t);
}

// ---------------- guscio posteriore ----------------
module guscio() {
  tb = T - COP;
  difference() {
    rbox(L, H, tb, R);
    // cavità interna
    translate([0, 0, FONDO]) rbox(L - 2*PARETE, H - 2*PARETE, tb, R - PARETE);
    // sedi magneti dal retro (incollati a filo)
    for (p = MAG_POS) translate([p[0], p[1], -0.01]) cylinder(d = MAG_D, h = MAG_T);
    // fori di centraggio
    for (p = PIN_POS) translate([p[0], p[1], -0.01]) cylinder(d = PIN_D + 2*GIOCO, h = PIN_H + 0.4);
    // pad pogo di servizio
    for (x = [-3, 0, 3]) translate([x, -16, -0.01]) cylinder(d = 1.6, h = FONDO + 1);
    // tasti
    for (y = TASTI_Y) translate([L/2 - PARETE - 1, y, TASTO_Z]) rotate([0, 90, 0]) cylinder(d = TASTO_D, h = PARETE + 2);
    // USB-C
    translate([0, -H/2 + PARETE/2, USB_Z]) cube([USB_W, PARETE + 2, USB_H], center = true);
  }
  // colonnine viti
  for (p = VITI) translate([p[0], p[1], FONDO - 0.01]) difference() {
    cylinder(d = 4.2, h = tb - FONDO);
    cylinder(d = 1.3, h = tb);
  }
  // nervature di appoggio batteria
  for (x = [-12, 12]) translate([x - 0.6, -15, FONDO - 0.01]) cube([1.2, 30, 1]);
}

// ---------------- coperchio con finestra ----------------
module coperchio() {
  difference() {
    union() {
      rbox(L, H, COP, R);
      // labbro che entra nel guscio
      translate([0, 0, -1.2]) difference() {
        rbox(L - 2*PARETE - 2*GIOCO, H - 2*PARETE - 2*GIOCO, 1.2, R - PARETE);
        translate([0, 0, -0.1]) rbox(L - 2*PARETE - 2.4, H - 2*PARETE - 2.4, 1.4, R - PARETE - 1);
      }
    }
    // finestra visibile
    translate([0, FIN_OFFSET_Y, -2]) rbox(FIN_W, FIN_H, COP + 4, 1);
    // battuta del vetro (dall'esterno)
    translate([0, FIN_OFFSET_Y, COP - VETRO_T]) rbox(VETRO_W, VETRO_H, VETRO_T + 0.1, 1.5);
    // viti svasate
    for (p = VITI) translate([p[0], p[1], -2]) {
      cylinder(d = 1.8, h = COP + 4);
      translate([0, 0, 2 + COP - 0.9]) cylinder(d1 = 1.8, d2 = 3.4, h = 0.91);
    }
    // icone incise dei tasti (sul bordo destro)
    for (i = [0:2]) translate([L/2 - 4, TASTI_Y[i], COP - 0.4])
      linear_extrude(0.5) text(["+", "OK", "-"][i], size = 2.2, halign = "center", valign = "center");
  }
}

// ---------------- piastra di aggancio (comune a tutti i supporti) ----------------
PIASTRA_T = 3;
module piastra() {
  difference() {
    rbox(L - 4, H - 4, PIASTRA_T, R - 1);
    // magneti con polarità opposta a quelli del modulo
    for (p = MAG_POS) translate([p[0], p[1], PIASTRA_T - MAG_T + 0.01]) cylinder(d = MAG_D, h = MAG_T);
  }
  for (p = PIN_POS) translate([p[0], p[1], PIASTRA_T - 0.01]) {
    cylinder(d = PIN_D, h = PIN_H - 0.5);
    translate([0, 0, PIN_H - 0.5]) cylinder(d1 = PIN_D, d2 = PIN_D - 1, h = 0.5);
  }
}

// ---------------- supporto universale (vite della clip da cintura) ----------------
ASOLA_W = 5.4;      // per vite M5 (usare 4,4 per M4)
ASOLA_L = 14;
STAFFA_T = 4;
module universale() {
  // la piastra è verticale, l'asse Y del modulo resta parallelo alla punta
  piastra();
  difference() {
    // staffa sotto la piastra
    translate([-(L-4)/2, -(H-4)/2 - 18, -STAFFA_T]) cube([L - 4, H - 4 + 18, STAFFA_T]);
    // asola per la vite (regolazione avanti/indietro)
    hull() for (y = [-(H-4)/2 - 14, -(H-4)/2 - 14 + ASOLA_L - ASOLA_W])
      translate([0, y + ASOLA_W/2, -STAFFA_T - 1]) cylinder(d = ASOLA_W, h = STAFFA_T + 2);
    // sede della testa della vite
    hull() for (y = [-(H-4)/2 - 14, -(H-4)/2 - 14 + ASOLA_L - ASOLA_W])
      translate([0, y + ASOLA_W/2, -1.5]) cylinder(d = ASOLA_W + 4, h = 2);
  }
  // spallette anti-rotazione da appoggiare al corpo dell'utensile
  for (x = [-(L-4)/2, (L-4)/2 - 2.5]) translate([x, -(H-4)/2 - 18, -STAFFA_T - 6]) cube([2.5, 18, 6]);
}

// ---------------- supporto da polso (cinturino 22 mm) ----------------
// Due coppie di anse (una sopra, una sotto) come un orologio: tra le anse 22,4 mm,
// foro passante Ø1,9 per la barretta a molla standard.
module polso() {
  piastra();
  for (s = [-1, 1], x = [-11.2 - 2.5, 11.2]) {
    y0 = s > 0 ? (H-4)/2 - 1 : -(H-4)/2 - 5;
    translate([x, y0, 0]) difference() {
      cube([2.5, 6, 4]);
      translate([-1, s > 0 ? 3.8 : 2.2, 2]) rotate([0, 90, 0]) cylinder(d = 1.9, h = 5);
    }
  }
}

// ---------------- base magnetica per superfici in acciaio ----------------
module magnetica() {
  translate([0, 0, 6]) piastra();
  difference() {
    rbox(L + 4, H + 4, 6, R + 2);
    for (p = MAG_POS) translate([p[0] * 1.2, p[1] * 1.2, -0.01]) cylinder(d = 12.2, h = 3.1);  // magneti Ø12x3
  }
}

// ---------------- assieme di controllo ----------------
module assieme() {
  color("dimgray") guscio();
  color("gainsboro") translate([0, 0, T - COP]) coperchio();
  // la piastra sta sotto il retro; i perni entrano nei fori del guscio
  color("steelblue", 0.7) translate([0, 0, -PIASTRA_T - 0.3]) piastra();
}

if (PEZZO == "assieme") assieme();
else if (PEZZO == "guscio") guscio();
else if (PEZZO == "coperchio") coperchio();
else if (PEZZO == "piastra") piastra();
else if (PEZZO == "universale") universale();
else if (PEZZO == "polso") polso();
else if (PEZZO == "magnetica") magnetica();
