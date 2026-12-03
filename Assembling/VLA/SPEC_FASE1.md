# VLA — Specifica tecnica di Fase 1 (baseline congelata)

Stato: bozza di congelamento del 2026-11-11, da confermare. I valori marcati **(stima)** sono
ordini di grandezza da formule chiuse, non risultati di modello; quelli marcati **(ipotesi)**
sono scelte mie su punti non ancora decisi.

## 1. Perimetro dello studio

| Voce | Decisione |
|---|---|
| Problema | **Diretto**: dati i disturbi, calcolare deformazione → RF |
| Disturbi | Ruote di reazione (micro-vibrazioni), ambiente, manovra di slew/scan |
| Ambiente | Coppie di pressione solare e gradiente di gravità, già nel simulatore DYCSYT **(ipotesi)** |
| Fuori perimetro | Termoelastico, errori di assemblaggio, spari di thruster, fasi di assemblaggio, giochi/microslip dei giunti |
| Controllore | Sintesi a cura dell'utente |
| Simulazioni temporali | Simulatore DYCSYT (restituisce tutte le grandezze richieste); Simscape come verifica incrociata |
| Pannelli solari | Inclusi come corpi flessibili SDTlib a 1 porta, parametri dell'utente **(ipotesi)** |

Atteso **(stima)**: deformazioni dinamiche di 1–50 µm contro una tolleranza di ~2,9 mm. Il
modello è lineare, quindi la deformazione scala con l'ampiezza del disturbo: una simulazione
vale per tutti i livelli della stessa sorgente.

## 2. RF

| Grandezza | Valore |
|---|---|
| Banda | S, 2 GHz MSS (3GPP NTN n256: UL 1980–2010 MHz, DL 2170–2200 MHz) |
| Frequenza di progetto | 2,185 GHz (λ = 137,2 mm) |
| Guadagno (efficienza 0,6) | 54,5 dBi |
| Larghezza di fascio a −3 dB | 0,32° (~200 km al nadir) |
| RMS superficiale totale | ≤ 2,9 mm (λ/48, 0,3 dB con Ruze) |
| Errore di puntamento | ≤ 0,03° (10% del fascio) |
| Feed | Segnaposto: feed singolo nel fuoco, taper di bordo −12 dB **(ipotesi)** |

L'RMS è solo un indicatore di filtro: le deformate modali sono correlate (squint, defocus,
coma) e la periodicità delle tiles genera grating lobes a ~3,5°. Il giudizio RF lo dà RIVIA.

## 3. Ottica e tassellatura

| Grandezza | Valore |
|---|---|
| Apertura proiettata | D = 30 m (ingombro reale 30,2 × 30,0 m, contorno esagonale) |
| Focale | F = 18 m (F/D = 0,6) |
| Clearance | 3 m (paraboloide genitore 66 m) |
| Superficie | z = (x² + y²)/(4F), x da 3 a 33 m, centro a x = 18 m |
| Inclinazione della corda | 26,6°; profondità 2,8 m |
| Distanza fuoco – centro riflettore | 22,5 m |
| Tiles | Esagoni da 2,6 m tra i lati (lato 1,5 m), 6 anelli, **127 tiles intere** |
| Tassellatura | Nel piano della corda, asse lungo (33,8 m) lungo x, proiettata sul paraboloide |
| Gioco tra tiles | 20 mm **(ipotesi)** |

## 4. Struttura e FEM

| Voce | Valore |
|---|---|
| Unità | SI (m, kg, N, Pa) |
| Generazione | BDF small-field scritto da Python; Patran solo per controllo visivo |
| Elementi tile | `CQUAD4`/`CTRIA3` + `PCOMP`, ~150–200 elementi per tile |
| Sandwich | Pelli CFRP quasi-isotrope 0,5 mm (E ≈ 100 GPa), core Al honeycomb 40 mm a 32 kg/m³ |
| Massa areica | 4,2 kg/m² con 30% per inserti e latch → riflettore ~3,1 t **(stima)** |
| Rigidezza flessionale | D ≈ 4,5·10⁴ N·m **(stima)** |
| Giunti | 2 latch per lato, `CBUSH` + spider `RBE2` |
| Rigidezza latch | 10⁷ N/m in traslazione, 10⁵ N·m/rad attorno al lato **(stima, da spazzare 10³–10⁶)** |
| Smorzamento modale | 0,5% nominale (0,2–2%) |
| Attacco al boom | Bordo inferiore: tile di vertice + le 2 adiacenti, spider rigido a un nodo P |
| Sensibilità | Attacco al centro sul retro |
| Boom | ~18 m, trave SDTlib parametrica (non nel modello Nastran) |
| Primo modo incastrato in P | ~0,05 Hz **(stima, da SOL 103)** |
| Bus | 4 t rigido **(ipotesi, dato dell'utente)** → inerzia trasversale ~1,1·10⁶ kg·m² |

## 5. Interfacce

Un solo run SOL 103 del riflettore incastrato in P alimenta tutta la catena.

| Destinazione | File | Funzione |
|---|---|---|
| SDTlib | `.f06` (+ `.bdf`) | `Nastran2SDT_1port` / `Nastran2SDT_Nport` |
| Simscape | `.f06` + `.bdf` | `Nastran2ROFS` → blocco Reduced Order Flexible Solid |
| Simulatore DYCSYT | stessi dati modali | stessa base, stesso ordine e normalizzazione dei modi |
| Post-processing RMS | `.op2` | pyNastran (forme modali su tutti i nodi) |

Carte obbligatorie: `MEFFMASS(ALL,GRID=P)=YES`, `VECTOR(SORT1,REAL)=ALL`, `PARAM,GRDPNT,P`,
`PARAM,COUPMASS,1`, `PARAM,POST,-1`, `EIGRL` con normalizzazione a massa, un solo
`SPC1,…,123456,P`. Troncamento a 20 Hz (~60 modi **(stima)**) più massa residua.

Da verificare: dimensione dell'f06 con `VECTOR=ALL` su ~25k nodi; funzionamento del p-code
SDTlib V1.10 in R2025b.

## 6. Disturbi

| Sorgente | Baseline |
|---|---|
| Slew | Rest-to-rest 1° (e 5°), profilo quintico θ_f(10τ³ − 15τ⁴ + 6τ⁵) |
| Durata slew | ~12 min per 1°, ~27 min per 5° con 0,2 N·m **(stima)** |
| Scan | Raster ±0,3° a ~0,001°/s **(ipotesi)** |
| Ruote | 4 in piramide; modello armonico F = Σ Cᵢ Ω² sin(2π hᵢ Ω t + φᵢ) |
| Sbilanciamenti | 0,7 g·cm statico, 30 g·cm² dinamico **(ipotesi, da datasheet)**; sweep 0–4000 rpm |
| Pressione solare | ~0,06 N·m **(stima)** |
| Gradiente di gravità | ≤ ~10⁻² N·m **(stima)** |

## 7. Dalla simulazione a RIVIA

1. Dalla simulazione: coordinate modali del riflettore η(t) e moto a 6 gradi di libertà di P
   rispetto al riferimento del feed.
2. Deformazione nodale: u(t) = Φ η(t) nel riferimento del riflettore.
3. Metrica di filtro: tolto il best-fit rigido con una proiezione pesata sull'illuminazione,
   RMS²(t) = ηᵀ Q η con Q precalcolata (n_modi × n_modi).
4. Istanti da passare: massimo RMS residuo e massimo errore di puntamento (2–3 snapshot).
5. Griglia RIVIA: passo λ/3 = 45,7 mm → ~320–355 mila punti. Le forme modali si interpolano
   una volta sola sulla griglia, **tile per tile** (lo spostamento è discontinuo ai giunti);
   ogni snapshot è poi un prodotto matrice–vettore.
6. A RIVIA va lo spostamento totale (moto rigido di P + Φ η), non quello depurato dal
   best-fit: lo squint sta nella parte rigida.

Da chiarire con RIVIA: componente richiesta (vettore 3D, normale o z), riferimento, unità,
trattamento dei punti che cadono nei giochi tra le tiles.
