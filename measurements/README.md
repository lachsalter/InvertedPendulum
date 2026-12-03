# Messungen

Die Regelung braucht ein Modell des Pendels (Bewegungsgleichungen und Zustandsraummodell in [`control.md`](../control.md)). Darin stehen Größen, die kein Datenblatt liefert: Schwerkraftmoment, Trägheitsmomente von Pendel und Rad und die Motorkonstanten. Hier steht, wie wir sie gemessen haben, warum so und mit welchem Ergebnis. Rohdaten und Auswerteskripte liegen im Repo, jede Auswertung lässt sich wiederholen.

## Übersicht

| Größe | Wert | Wozu | Messung | Datum |
|---|---|---|---|---|
| $R$ | 4,8 Ω pro Phase (9,6 Ω zwischen zwei Anschlüssen) | Motormodell: Strom aus Spannung | [Multimeter](#wicklungswiderstand-r) | 2. 12. 2026 |
| $m g l$ | 0,221 N·m | Schwerkraftmoment: Systemmatrix, Aufschwingenergie | [Waage](#schwerkraftmoment-mgl) | 3. 12. 2026 |
| $J = I_p + I_w$ | 0,00249 kg·m² | Trägheit des Pendels mit festgehaltenem Rad | [Schwingungsdauer](#trägheitsmoment-des-pendels-ip) | 3. 12. 2026 |
| $I_p$ | 0,00217 kg·m² | Pendelgleichung: wie stark ein Moment das Pendel beschleunigt | $J - I_w$ | 3. 12. 2026 |
| $k_e$ | 0,138 V/(rad/s) | Gegen-EMK: Moment fällt mit der Raddrehzahl | [Spannungssprünge](#gegen-emk-konstante-ke) | 3. 12. 2026 |
| $I_w$ | 0,000318 kg·m² | Radgleichung: wie stark ein Moment das Rad beschleunigt | [Pulse am hängenden Pendel](#radträgheit-iw-und-drehmomentkonstante-kt) | 3. 12. 2026 |
| $k_t$ | 0,158 N·m/A (mit $R$ = 4,8 Ω) | Moment pro Strom | Pulse und Zeitkonstante | 3. 12. 2026 |
| $k_t / R$ | 0,033 N·m/V | Moment pro Volt im Stillstand, das eigentliche Stellglied | direkt aus $I_w$, $k_e$, $\tau_m$ | 3. 12. 2026 |
| Rastmoment | Totzone bis etwa 0,35 V (≈ 4–9 mN·m), Rastungen 22 bzw. 44 pro Umdrehung | Nichtlinearität des Stellglieds um Raddrehzahl null | [Spannungsrampen](#rastmoment) | 3. 12. 2026 |

Winkel und Drehzahlen sind mechanisch (rad, rad/s). Spannungen beziehen sich auf den Sollwert $u_q$ der ESC-Firmware (Amplitude der Strangspannung, [`firmware/esc/Core/Inc/foc.hpp`](../firmware/esc/Core/Inc/foc.hpp)).

## Ergebnis: Motormodell

Im Spannungsmodus (ESC-Firmware, Pendel und Rad ohne Strommessung) gilt für das Moment des Motors auf das Rad:

$$
\tau = 0{,}033\ \tfrac{\text{N·m}}{\text{V}} \cdot \bigl(u_q - 0{,}12\ \text{V} \cdot \operatorname{sign}(\omega) - 0{,}138\ \tfrac{\text{V}}{\text{rad/s}} \cdot \omega\bigr)
$$

$\omega$ ist die Raddrehzahl relativ zum Pendel. Die 0,12 V decken Reibung und den Spannungsverlust durch die Totzeit der Endstufe. Das Pendel erfährt $-\tau$.

Folgerungen:

- **Moment im Stillstand:** 0,10 N·m bei 3 V, 0,22 N·m bei der vollen nutzbaren Spannung $V_\text{bus}/\sqrt3$ ≈ 6,7 V (12 V Versorgung). Das ist gerade $m g l$: Der Motor kann das waagerechte Pendel halten, aber nicht direkt hochheben. Das Aufschwingen muss über mehrere Schwingungen pumpen.
- **Höchstdrehzahl des Rads** bei 12 V: etwa 48 rad/s (460 U/min). Die Abschaltgrenze des ESC (100 rad/s) wird nie erreicht.
- **Gegen-EMK** bei 20 rad/s: 2,8 V. Sie muss ins Modell (siehe [`control.md`](../control.md), „Gegen-EMK im Spannungsmodus“).
- **Mechanische Zeitkonstante** des Rads bei festgeklemmtem Pendel: 70 ms.
- **Totzone um Raddrehzahl null:** Steht das Rad, bewegt es sich unter etwa 0,07 V gar nicht und läuft erst ab 0,25–0,4 V sicher los ([Rastmoment](#rastmoment)). Die Formel oben gilt nur, solange das Rad dreht.
- **Vorzeichen:** Positives $u_q$ dreht das Rad in negativer Richtung, im ESC-Encoder (Ausrichtung `direction −1`) wie in der Nucleo-Telemetrie. Pendel-Encoder und Rad-Encoder (relativ zum Pendel) zählen gleich herum.

## Wicklungswiderstand R

**Wozu:** Im Spannungsmodus bestimmt $R$, wie viel Strom und damit Moment eine Spannung im Stillstand erzeugt. Ohne Strommessung im ESC ist $R$ auch die Grundlage für einen geschätzten Strom (Stufe 2 in [`firmware/esc/spec.md`](../firmware/esc/spec.md)).

**Messung:** Multimeter zwischen je zwei Motoranschlüssen, Messleitungen 0 Ω, Raumtemperatur. Alle drei Paare (A–B, B–C, A–C): 9,6 Ω.

**Ergebnis:** $R$ = 9,6 Ω / 2 = 4,8 Ω pro Phase (Sternschaltung). iFlight nennt 11,1 Ω ± 5 %, der gemessene Wert gilt. Details in [`GM4108H-120T_specs.md`](../hardware/datasheets/GM4108H-120T_specs.md).

## Schwerkraftmoment mgl

**Wozu:** $m g l$ ist das größte Moment, mit dem die Schwerkraft am Pendel zieht (Pendel waagerecht), allgemein $m g l \sin\theta$. Es steht in der Systemmatrix ($a = m g l / I_p$), bestimmt, wie schnell das Pendel aus der oberen Lage kippt, und die Energie fürs Aufschwingen ($2 m g l$).

**Messung:** Pendel komplett (Arm, Motor, Rad, Encoder), Arm waagerecht, Motorende auf einer Küchenwaage, genau unter der Motorachse. Die Waage zeigt 225 g. Hebelarm = Abstand Pendelachse–Motorachse = 100 mm laut [`swing_arm.FCStd`](../hardware/mechanics/cad/swing_arm.FCStd) (Bohrung der Pendelwelle bei x = 100 mm, Motoraufnahme bei x = 0; die STL hat dieselben Maße).

**Ergebnis:** $m g l$ = 0,225 kg · 9,81 m/s² · 0,100 m = **0,221 N·m** ($m l$ = 0,0225 kg·m). $m$ und $l$ einzeln braucht das Modell nicht. Aufschwingen von unten nach oben braucht 0,44 J.

**Fehler:** Je Millimeter neben der Motorachse 1 %, Schräglage von 10° etwa 1,5 %.

## Trägheitsmoment des Pendels Ip

**Wozu:** $I_p$ sagt, wie stark ein Moment das Pendel beschleunigt (Pendelgleichung $I_p \ddot\theta = \ldots$). Definition in [`control.md`](../control.md): Pendel mit Radmasse, ohne Eigendrehung des Rads.

**Messung:** Ein physikalisches Pendel schwingt mit $T = 2\pi \sqrt{I / (m g l)}$. Mit bekanntem $m g l$ folgt $I$ aus der Periodendauer. Motor aus, Pendel hängend auf etwa 60° angehoben, losgelassen, 20 s mit `pendulum-telemetry --csv` aufgezeichnet (200 Hz).

Daten: [`2026-12-03_pendel_schwingung.csv`](2026-12-03_pendel_schwingung.csv)

**Auswertung:**

1. Winkel = `pend_counts` · 360° / (4 · `pend_ppr`), Ruhelage (Mittelwert nach dem Ausschwingen, 0,18°) abziehen.
2. Aufwärts-Nulldurchgänge suchen, zwischen zwei Messpunkten linear interpoliert (genau auf etwa 0,1 ms statt 5 ms). Abstand zweier Durchgänge = eine Periode.
3. Mit `fly_counts` prüfen, ob das Rad mitdreht.

**Befund: Das Rad dreht mit.** Bei ausgeschaltetem Motor hält das Rastmoment des Gimbalmotors das Rad am Pendel fest, sobald die Ausschläge klein sind (ab etwa 6° ist der Radwinkel relativ zum Pendel konstant). Bei großen Ausschlägen rutscht es teilweise durch, diese Perioden sind kürzer (0,646–0,656 s) und unbrauchbar. In der festgehaltenen Phase misst die Schwingung also $J = I_p + I_w$.

**Ergebnis:** Vier Perioden mit festgehaltenem Rad, Ausschläge 6° bis 2,5° (Fehler durch großen Ausschlag < 0,1 %), Streuung ±0,4 %, $T$ = 0,668 s:

```math
J = I_p + I_w = \frac{m g l\,T^2}{4\pi^2} = \frac{0{,}2207 \cdot 0{,}4462}{39{,}48}\ \text{kg·m}^2 = 0{,}00249\ \text{kg·m}^2,
\qquad I_p = J - I_w = 0{,}00217\ \text{kg·m}^2 .
```

Plausibel: Säße die ganze Masse an der Motorachse, wäre $I = m l \cdot 0{,}1\ \text{m}$ = 0,00225 kg·m².

**Dämpfung:** Pro Periode bleiben etwa 77 % des Ausschlags. Gegen Ende nimmt er gleichmäßig um etwa 1,2° pro Periode ab, typisch für trockene Reibung. Daraus folgt für das Pendellager (mit Kabeln) ein Reibmoment von etwa $0{,}021\ \text{rad} \cdot m g l / 4$ ≈ 0,0012 N·m (bei trockener Reibung sinkt der Ausschlag pro Periode um $`4\,\tau_\text{Reibung} / (m g l)`$). Nach etwa 8 s steht das Pendel.

## Gegen-EMK-Konstante ke

**Wozu:** Dreht das Rad, erzeugt der Motor eine Gegenspannung $k_e \omega$, die von der angelegten Spannung abgeht. Bei gleichem Sollwert sinkt das Moment mit der Raddrehzahl. Das muss ins Modell, sonst stimmt die Regelung nur bei stehendem Rad.

**Messung:** Pendel festgeklemmt (das Gegenmoment würde es sonst auslenken), ESC im Bench-Modus, Nucleo an (versorgt den Encoder). Das Skript [`host/scripts/esc_ke_step.py`](../host/scripts/esc_ke_step.py) fährt Spannungssprünge von je 3 s mit $u_q$ = ±1, ±1,5, ±2, ±2,5, ±3 V über die Bench-Konsole und zeichnet deren Monitorzeilen auf (50 Hz).

Daten: [`2026-12-03_esc_ke_spruenge.csv`](2026-12-03_esc_ke_spruenge.csv)

**Auswertung:** Am Ende jedes Sprungs dreht das Rad konstant. Dann gilt $`u_q = R\,i_q + k_e\,\omega`$, wobei $i_q$ nur noch die Reibung deckt. Mit mehreren Spannungen ergibt sich eine Gerade; $k_e = 1/\text{Steigung}$, die Reibung steckt im Achsenabschnitt und fällt heraus. Die Drehzahl ist die Steigung des Radwinkels über der letzten Sekunde (die Drehzahlspalte des ESC ist eine Count-Differenz über 1 ms, 0,77 rad/s pro Count, zu grob). Die Drift innerhalb dieser Sekunde lag überall unter 0,03 rad/s: eingeschwungen.

| $u_q$ | 1 V | 1,5 V | 2 V | 2,5 V | 3 V |
|---|---|---|---|---|---|
| $\omega$ bei $+u_q$ | −6,35 | −9,95 | −13,57 | −17,17 | −20,78 rad/s |
| $\omega$ bei $-u_q$ | +6,40 | +10,03 | +13,67 | +17,33 | +21,01 rad/s |

**Ergebnis:** $k_e$ = 0,1386 (positiv) bzw. 0,1369 V/(rad/s) (negativ), Mittel **0,138 V/(rad/s)**. Abweichung der Punkte von der Geraden ≤ 0,013 rad/s. Achsenabschnitt **0,12 V** (Reibung und Totzeit der Endstufe, 800 ns bei 25 kHz).

Daraus: KV ≈ 60 / (2π · √3 · $k_e$) ≈ 40 U/min/V. Die Herstellerangaben (26–28 bzw. 51–54) stimmen beide nicht.

**Zeitkonstante:** Eine Exponentialkurve an den Anlauf jedes Sprungs gibt bei allen zehn Sprüngen $\tau_m$ = 69–70 ms (Mittel 69,5 ms). Sie wird unten für $k_t$ gebraucht.

## Radträgheit Iw und Drehmomentkonstante kt

**Wozu:** $I_w$ sagt, wie stark ein Moment das Rad beschleunigt (Radgleichung), und gehört mit $I_p$ in das Modell. $k_t$ verknüpft Strom und Moment; ohne Strommessung zählt davon nur $k_t / R$, das Moment pro Volt. Der G-Code des Rads liefert eine Rechnung ($I_w$ ≈ 0,00030 kg·m² ohne Rotor), die Zeitkonstante mit der Lehrbuchannahme $`k_t = 1{,}5\,k_e`$ dagegen 0,00041 kg·m². Die Messung sollte klären, was stimmt.

**Prinzip:** Motormoment, Rastmoment und Radlagerreibung wirken zwischen Rad und Pendel und ändern den Gesamtdrehimpuls nicht. Von außen wirken nur die Schwerkraft und die Reibung im Pendellager. Ab Ruhe, zweimal integriert:

```math
J\,\Delta\theta(t) + I_w\,\Delta\varphi(t) = -\iint \bigl(m g l \sin\theta + \tau_\text{Lager}\bigr)\,dt\,dt
```

$\theta$: Pendelwinkel ab der Ruhelage, $\varphi$: Radwinkel relativ zum Pendel (beide aus der Nucleo-Telemetrie). $J$ ist aus der Schwingung bekannt; es stehen nur Winkel darin, keine Ableitungen, und keine Motorkonstante. $I_w$ folgt aus einem Least-Squares-Fit über die ersten 0,4 s jedes Pulses, wo das Motormoment überwiegt.

**Messung:** Pendel hängend und frei, Nucleo zeichnet die Telemetrie auf, der ESC bekommt Pulse von 300 ms, abwechselnd +2 V und −2 V, je dreimal. Vor jedem Puls wartet das Skript, bis Pendel und Rad 1,5 s stillstehen. Das Pendel schlägt etwa 8° aus, das Rad dreht 240°. Skript: [`host/scripts/iw_pulse.py`](../host/scripts/iw_pulse.py), an einem simulierten Pendel geprüft (trifft $I_w$ und $k_t$ auf 1 %, solange die Lagerreibung stimmt; 0,0018 N·m daneben ergibt etwa 7 %).

Daten: [`2026-12-03_iw_pulse.csv`](2026-12-03_iw_pulse.csv)

| Puls | $I_w$ (kg·m²) | $J$ frei gefittet (kg·m²) | $k_t$ direkt (N·m/A) |
|---|---|---|---|
| +2 V | 0,000309 | 0,00250 | 0,153 |
| −2 V | 0,000324 | 0,00253 | 0,162 |
| +2 V | 0,000312 | 0,00248 | 0,159 |
| −2 V | 0,000326 | 0,00254 | 0,162 |
| +2 V | 0,000311 | 0,00248 | 0,151 |
| −2 V | 0,000327 | 0,00252 | 0,163 |

**Ergebnis:** $I_w$ = **0,000318 kg·m²** (Streuung 2,5 %; positive Pulse etwa 5 % unter den negativen, vermutlich unsymmetrische Lagerreibung). Das bestätigt die G-Code-Rechnung mit Rotor (0,00032). Frei mitgefittet kommt $J$ = 0,00248–0,00254 kg·m² heraus, unabhängig bestätigt aus der Schwingung (0,00249).

$k_t$ auf zwei Wegen:

- aus der Zeitkonstante $\tau_m = I_w R / (k_t k_e)$: $k_t = I_w R / (k_e \tau_m)$ = 0,159 N·m/A,
- direkt aus dem Drehimpuls des Rads am Pulsende, $`I_w \omega_\text{abs} = (k_t/R) \int (u_q - 0{,}12\ \text{V} - k_e |\dot\varphi|)\,dt`$: 0,158 N·m/A.

Also $k_t$ ≈ **0,158 N·m/A = 1,15 $k_e$**, nicht 1,5 $k_e$. Ohne Strommessung lassen sich $k_t$ und $R$ nicht trennen; wahrscheinlich ist der wirksame Widerstand größer als 4,8 Ω (Totzeit der Endstufe wirkt bei kleinen Strömen wie ein Widerstand, dazu Leitungen und Erwärmung), oder drehzahlabhängige Eisenverluste stecken im gemessenen $k_e$. Für das Modell zählt nur das gemessene Moment pro Volt: $`k_t / R = I_w / (\tau_m\,k_e)`$ = **0,033 N·m/V**.

## Rastmoment

**Wozu:** Der Gimbalmotor hat ein spürbares Rastmoment: Das Rad rastet auch ohne Strom in festen Stellungen ein (siehe [Pendelschwingung](#trägheitsmoment-des-pendels-ip): bei kleinen Ausschlägen hält es das Rad am Pendel fest). Für die Regelung ist das eine Totzone des Stellglieds, wenn das Rad steht oder die Drehrichtung wechselt. Gemessen wird, ab welcher Spannung $u_q$ sich das Rad bewegt und losläuft, weil der Regler eine Spannung ausgibt (die Totzeit der Endstufe wirkt dort mit).

**Messung:** Rampe auf dem ESC-Bench-Modus, $u_q$ in Schritten von 5 mV alle 0,2 s ab 0 V, bis das Rad eine Abbruchstrecke gedreht hat, dann aus. Das Rad läuft aus und rastet ein; danach 3 s Pause. Pendel hängend und frei: Solange das Rad nicht losbricht, heben sich Motor- und Rastmoment im Motor auf, das Pendel merkt nichts. Versorgung 12 V (11,6 V am ESC). Skript: [`host/scripts/esc_cogging.py`](../host/scripts/esc_cogging.py), Auswertung mit `--analyze <csv>`.

Zwei Durchgänge:

1. [`2026-12-03_rastmoment.csv`](2026-12-03_rastmoment.csv): 40 Rampen, Richtung jedes Mal gewechselt, Abbruch bei 16 Counts (0,7°). Die Schwelle lag noch im elastischen Bereich: Das Rad federte nach dem Abschalten in dieselbe Rastung zurück (alle Ruhelagen innerhalb von 1,1°). Ergebnis nur: erste Bewegung bei 0,07 V, 16 Counts bei 0,16 V.
2. [`2026-12-03_rastmoment_2.csv`](2026-12-03_rastmoment_2.csv): 30 Rampen in Blöcken zu fünf gleicher Richtung, Abbruch bei 120 Counts (5,3°). So wandert das Rad über viele Rastungen (Ruhelagen über 73° verteilt).

**Ergebnis (Durchgang 2):** Es gibt keine scharfe Losbrechspannung. Jede Rampe läuft gleich ab:

| Phase | Spannung | Verhalten |
|---|---|---|
| Totzone | unter 0,07 V (Median 0,073 V) | keine Bewegung |
| Kriechen | bis etwa 0,25 V | Das Rad gibt schrittweise nach und kommt bei jeder Spannung wieder zur Ruhe, im Mittel 8 V/rad. Bis zu etwa 40 Counts (1,7°) |
| Sprung | Median 0,265 V (meist 0,24–0,30 V) | Das Rad springt um 30–45 Counts in die nächste Lage und kriecht dort weiter |
| Weglaufen | Median 0,35 V (meist 0,27–0,41 V) | 120 Counts erreicht |

Beide Richtungen gleich (Weglaufen: 0,355 V positiv, 0,330 V negativ). Drei Rampen liefen schon bei 0,06–0,1 V los; das Rad stand dort zufällig an einer flachen Stelle.

Beispiel, Rampe 6 (Auslenkung in Counts, 1 Count = 0,044°):

```
u_q:   0,08  0,12  0,16  0,20  0,24  0,26 │ 0,265 │ 0,28  0,30  0,32 │ 0,33 V
Rad:    +2    +4    +7   +11   +18   +35  │  +68  │  +69   +73   +82 │ läuft weg
```

**Rastungsperiode:** Die Ruhelagen nach dem Auslaufen liegen stromlos in mechanischen Rastungen. Wie stark sie sich bei $n$ Rastungen pro Umdrehung häufen (1 = alle in derselben Phase, 0,19 = Zufall bei 29 Ruhelagen):

| $n$ pro Umdrehung | 22 (Pole) | 24 (Nuten) | 44 | 48 | 264 (kgV, „Nutrastung“) |
|---|---|---|---|---|---|
| Häufung | 0,72 | 0,61 | 0,74 | 0,39 | 0,08 |

Die Nutrastung mit 264 pro Umdrehung (1,36°), die man bei 24 Nuten und 22 Polen erwartet, ist kaum vorhanden. Dominant sind 44 pro Umdrehung (8,2°). 22 und 24 lassen sich bei 73° Spannweite kaum trennen, 44 und 48 deutlich. Rastmomente im Takt der Polzahl entstehen typischerweise durch Toleranzen im Stator (ungleiche Zähne oder Luftspalt), bei günstigen Gimbalmotoren üblich. Es passt zum Verlauf: Die steilste Stelle einer 8,2°-Rastung liegt ein Viertel davon (46 Counts) neben der Ruhelage, genau dort springt das Rad.

**Moment:** Grob $(u_q - 0{,}12\ \text{V}) \cdot 0{,}033\ \text{N·m/V}$: etwa 5 mN·m beim Sprung, 7,6 mN·m beim Weglaufen (10–90 %: 3–9 mN·m). Unsicher, weil der Strom hier unter 0,1 A liegt und die Totzeit einen unbekannten Teil von $u_q$ schluckt. Die Größenordnung passt zur Pendelschwingung, bei der das Rad bei 3–4 mN·m durchrutschte. Zum Vergleich: Die Schwerkraft erzeugt 4–9 mN·m bei 1–2,5° Pendelneigung.

**Folgen für die Regelung:**

- Dreht das Rad, mittelt sich das Rastmoment weg (bei 1 rad/s sind es schon 7 Rastungen pro Sekunde); das lineare Modell gilt.
- Steht das Rad oder wechselt es die Richtung, wirkt bis etwa 0,35 V eine Totzone mit ruckartigem Losbrechen. Das kann ein Hin-und-her-Pendeln von 1–2° um die Senkrechte erzeugen.
- Gegenmittel: das Rad nicht ganz zum Stehen kommen lassen (kleine Grunddrehzahl), eine Totzonen-Kompensation im Regler (bei kleinen Sollwerten über die Totzone springen) oder eine Totzeit-Kompensation in der ESC-Firmware, die den elektrischen Anteil verkleinert.

## Offene Punkte

- **Rad wiegen:** Gegenprobe zu den 62 g aus dem G-Code. Mit `python3 gcode_inertia.py <gcode> --mass <g>` ([`hardware/mechanics/cad/`](../hardware/mechanics/cad/gcode_inertia.py)) lässt sich das berechnete $I_w$ auf das Gewicht skalieren.
- **$k_t$ mit Strom:** Erst mit Strommessung im ESC (Stufe 3) messbar, für den Spannungsmodus nicht nötig.
- **Temperatur:** $R$ steigt um etwa 0,4 %/K. Alle Messungen bei Raumtemperatur und kurzen Lasten.
- **Rastungsperiode über eine ganze Umdrehung:** Die Ruhelagen der Rastmoment-Messung decken nur 73° ab. Mit mehr Rampen (`--runs 100 --block 10`) ließe sich 22 gegen 24 pro Umdrehung sicher trennen. Für die Regelung nicht nötig.
