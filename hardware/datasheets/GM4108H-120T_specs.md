# iPower GM4108H-120T – Herstellerangaben

Es gibt kein offizielles Datenblatt. Die Werte stammen von der Produktseite des iFlight-Shops:
<https://shop.iflight.com/ipower-motor-gm4108h-120t-brushless-gimbal-motor-pro217> (abgerufen Dezember 2026).

## Angaben des Herstellers

| Parameter | Wert |
|---|---|
| Modell | GM4108H |
| Außendurchmesser | Ø 47 ± 0,05 mm |
| Konfiguration | 24N/22P (24 Nuten, 22 Pole, also 11 Polpaare) |
| Motorhöhe | 22,7 ± 0,2 mm |
| Hohlwelle außen | Ø 10 −0,008/−0,012 mm |
| Hohlwelle innen | Ø 8 +0,05/0 mm |
| Kabellänge | 265 ± 3 mm |
| Kabelquerschnitt | AWG 24 |
| Gewicht | 124 ± 0,5 g |
| Stecker | Dupont, Raster 2,5 mm |
| Leerlaufstrom | 0,07 ± 0,1 A |
| Leerlaufspannung | 20 V |
| Leerlaufdrehzahl | 513–567 U/min |
| Laststrom | 1,5 A |
| Lastspannung | 20 V |
| Lastmoment | 1200–1800 g·cm |
| Innenwiderstand | 11,1 Ω ± 5 % (temperaturabhängig) |
| Hochspannungsprüfung | DC 500 V, 1 mA, 2 s |
| Rundlauf Rotorgehäuse | ≤ 0,1 mm |
| Drehrichtung | im Uhrzeigersinn (im Shop „Steering (axle extension)“, Bezugsseite nicht eindeutig) |
| Hochtemperaturtest | 100 h bei 60 °C, nach 24 h bei Raumtemperatur wieder normal funktionsfähig |
| Tieftemperaturtest | 100 h bei −20 °C, nach 24 h bei Raumtemperatur wieder normal funktionsfähig |
| Maximale Leistung | ≤ 25 W |
| Betriebsspannung | 3–5S LiPo (ca. 11,1–21 V; der Shop schreibt „Working current“) |
| Betriebsbedingungen | −20 bis 60 °C, 10–90 % relative Luftfeuchte |

## Abgeleitete Werte (nicht vom Hersteller)

| Größe | Wert | Herleitung |
|---|---|---|
| KV | ca. 26–28 U/min/V | Leerlaufdrehzahl ÷ 20 V |
| Lastmoment | ca. 0,12–0,18 N·m | 1200–1800 g·cm × 9,81 × 10⁻⁵ |
| Blockierstrom bei 12 V (Rotor festgehalten, volle Spannung an der Wicklung) | ca. 1,1 A | 12 V ÷ 11,1 Ω. Ohne Drehung gibt es keine Gegen-EMK, nur der Wicklungswiderstand begrenzt den Strom. Nicht zu verwechseln mit dem Leerlaufstrom (0,07 A bei frei drehendem Motor) |

## Eigene Messungen

| Größe | Wert | Hinweis |
|---|---|---|
| Höhe | 23 mm | 0,1 mm über der Herstellerangabe 22,7 ± 0,2 mm, im Rahmen der Messgenauigkeit |
| Rotor-Lochbild | 4× M3, 90° versetzt, Lochkreis Ø 30 mm | Grundlage für die Schwungräder (Teile 10–12) |
| Wicklungswiderstand zwischen zwei Anschlüssen (R_LL) | 9,6 Ω | Alle drei Paare (A–B, B–C, A–C) gleich. Multimeter, Widerstand der Messleitungen 0 Ω, Raumtemperatur. Für SimpleFOC `phase_resistance` = R_LL / 2 = 4,8 Ω (Ersatzwert einer Sternschaltung). Strom im Stillstand bei Uq = 6 V (Maximum bei 12 V Versorgung): ca. 1,25 A |
| Gegen-EMK-Konstante k_e | 0,138 V/(rad/s) | Spitzenwert der Strangspannung pro rad/s mechanisch (entspricht dem Sollwert u_q der ESC-Firmware). Spannungssprünge 1–3 V in beide Richtungen auf dem B-G431B-ESC1, Gerade durch die Enddrehzahlen, beide Richtungen auf 1,2 % gleich. Herleitung in [`measurements/README.md`](../../measurements/README.md#gegen-emk-konstante-ke) |
| KV | ca. 40 U/min/V | Aus k_e: 60 / (2π · √3 · k_e), Leerlaufdrehzahl pro Volt Versorgung bei Raumzeigermodulation. Liegt zwischen den beiden Herstellerangaben |
| Drehmomentkonstante k_t | 0,158 N·m/A (mit R = 4,8 Ω) | Aus Spannungspulsen am hängenden Pendel (Drehimpulsbilanz) und der mechanischen Zeitkonstante. 1,15 · k_e statt der theoretischen 1,5 · k_e; ohne Strommessung sind k_t und R nicht trennbar, gemessen ist k_t / R = 0,033 N·m/V. Siehe [`measurements/README.md`](../../measurements/README.md#radträgheit-iw-und-drehmomentkonstante-kt) |

## Widersprüche zwischen den Quellen

- **Leerlaufdrehzahl:** iFlight nennt 513–567 U/min bei 20 V (KV 26–28), RobotShop 1025–1089 U/min (KV 51–54). Gemessen ist KV ≈ 40 U/min/V (siehe Eigene Messungen), also keine der beiden Angaben.
- **Innenwiderstand:** iFlight nennt 11,1 Ω ± 5 %, gemessen sind 9,6 Ω, also etwa 13 % weniger. Der gemessene Wert gilt.
