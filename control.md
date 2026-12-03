# Theorie: Regelung des Reaktionsrad-Pendels

Testaufbau: Pendel am Tisch gelagert, dreht nur um die Pendelachse. Am Pendelende sitzt der Motor mit Schwungrad. Geregelt wird in der instabilen oberen Lage.

## Größen

| Symbol | Bedeutung |
|---|---|
| $\theta$ | Pendelwinkel, gemessen vom Encoder an der Pendelachse ($\theta = 0$: Encoder-Nullpunkt) |
| $\theta_b$ | tatsächlicher Gleichgewichtspunkt (Schwerpunkt senkrecht über der Achse), in Encoder-Koordinaten |
| $\varphi$ | Radwinkel relativ zum Pendel, gemessen vom Motor-Encoder |
| $\tau$ | Motormoment auf das Rad; das Pendel erfährt $-\tau$ (actio = reactio) |
| $I_p$ | Trägheitsmoment des Pendels um die Achse (inkl. Radmasse, ohne Raddrehung) |
| $I_w$ | Trägheitsmoment des Rads um seine eigene Achse |
| $m,\ l$ | Gesamtmasse, Abstand Schwerpunkt–Achse |

Das System hat **zwei Freiheitsgrade**: $\theta$ und $\varphi$.

## Bewegungsgleichungen

$$
\begin{aligned}
\text{Pendel:}\quad & I_p\,\ddot\theta = m g l \sin(\theta - \theta_b) - \tau \\
\text{Rad:}\quad & I_w\,(\ddot\theta + \ddot\varphi) = \tau
\end{aligned}
$$

Das Motormoment $\tau$ ist die Stellgröße und steht in beiden Gleichungen. Addiert man sie, fällt es heraus:

$$
\dot L = m g l \sin(\theta - \theta_b), \qquad L = I_p\,\dot\theta + I_w\,(\dot\theta + \dot\varphi)
$$

$L$ ist der Gesamtdrehimpuls von Pendel und Rad. Der Motor kann ihn nicht ändern, nur zwischen Pendel und Rad verschieben. Ändern kann ihn nur die Schwerkraft.

## Linearisiertes Zustandsraummodell

Um die obere Lage ($\sin x \approx x$), mit $a = m g l / I_p$ und Zustand $x = (\theta - \theta_b,\ \dot\theta,\ \dot\varphi)$:

$$
\dot x =
\begin{pmatrix} 0 & 1 & 0 \\ a & 0 & 0 \\ -a & 0 & 0 \end{pmatrix} x
+ \begin{pmatrix} 0 \\ -1/I_p \\ 1/I_w + 1/I_p \end{pmatrix} \tau
$$

- Die $\dot\varphi$-Spalte ist null: Die Raddrehzahl wirkt (im Idealmodell) nicht auf das Pendel zurück.
- Die $\dot\varphi$-Zeile hängt von $\theta$ ab: Der Pendelwinkel wirkt auf das Rad. Die Kopplung läuft nur in diese Richtung.
- Der Radwinkel $\varphi$ selbst kommt nicht vor und wird zum Stabilisieren nicht gebraucht (nur, um auch die Raddrehzahl auf null zu regeln, siehe Restdrehzahl).

## Warum $\theta$ und $\dot\theta$ nicht reichen

Ein PD-Regler auf $\theta$ kann das Pendel stabilisieren, hält es aber am **Encoder-Nullpunkt**. Der fällt nie exakt mit $\theta_b$ zusammen (Encoder-Offset, Schwerpunkt, Kabel, Tischneigung). Das Pendel bei $\theta = 0$ ruhig zu halten ($\ddot\theta = 0$) braucht dann ein konstantes Moment

$$
\tau = m g l \sin(-\theta_b) \neq 0,
$$

das nie das Vorzeichen wechselt. Nach der Radgleichung beschleunigt das Rad dadurch ständig, $\dot\varphi$ wächst linear. Irgendwann erreicht der Motor seine Drehzahlgrenze, liefert kein Netto-Moment mehr, und das Pendel fällt. Ein I-Anteil auf $\theta$ verschlimmert das, weil er das Pendel noch fester auf den falschen Nullpunkt zwingt.

$\ddot\theta = 0$ taugt nicht als Kriterium: Es gilt in jedem Winkel, solange der Motor die Schwerkraft gerade ausgleicht.

## Das Rad als Schwerkraftsensor

Hält man das Pendel ruhig ($\ddot\theta = 0$), folgt aus der Summengleichung:

$$
I_w\,\ddot\varphi = m g l \sin(\theta - \theta_b)
$$

Die Radbeschleunigung misst bei ruhendem Pendel direkt das Schwerkraftmoment, also den Abstand zum **wahren** Gleichgewichtspunkt. Encoder-Nullpunkt und Motormodell kommen darin nicht vor. Das funktioniert nur wegen der Kopplung: Dasselbe Moment, das das Pendel gegen die Schwerkraft hält, beschleunigt das Rad (actio = reactio). Säße der Motor am Tisch, ginge die Reaktion in den Tisch, und diese Information wäre verloren.

$\ddot\varphi = 0$ im Mittel heißt also: Pendel steht im Gleichgewichtspunkt. Zurückgeführt wird $\dot\varphi$ statt $\ddot\varphi$:

- $\ddot\varphi$ ist im Wesentlichen das eigene Stellsignal $\tau$ und als zweite Ableitung des Encoders stark verrauscht.
- $\dot\varphi$ ist das Integral davon. Die Rückführung von $\dot\varphi$ erzwingt im Mittel $\ddot\varphi = 0$ und begrenzt die Raddrehzahl. Auf null geht sie dabei nur ohne Encoder-Offset (siehe Restdrehzahl unten).

## Regelgesetz: Zustandsrückführung

$$
u = k_1\,\theta + k_2\,\dot\theta + k_3\,\dot\varphi
$$

Das ist gleichwertig zu einer Kaskade:

$$
\theta_\text{ref} = -\frac{k_3}{k_1}\,\dot\varphi \quad\text{(langsam)}, \qquad
u = k_1\,(\theta - \theta_\text{ref}) + k_2\,\dot\theta \quad\text{(schnell)}
$$

Die äußere Schleife verschiebt den Sollwinkel, bis das Rad nicht mehr beschleunigt. So findet der Regler den wahren Gleichgewichtspunkt selbst. Die Kaskade ist leichter von Hand einzustellen; LQR berechnet $k_1$ bis $k_3$ gemeinsam aus dem Modell.

**Restdrehzahl:** Im stationären Zustand gilt $\ddot\varphi = 0$, also $\tau = 0$ und damit $\theta = \theta_b$. Mit $u = 0$ folgt daraus

$$
\dot\varphi_\infty = -\frac{k_1}{k_3}\,\theta_b .
$$

Das Pendel steht im wahren Gleichgewichtspunkt, das Rad dreht aber mit konstanter Drehzahl proportional zum Encoder-Offset weiter (die äußere Schleife ist rein proportional). Mit den Werten des Originals ($k_1/k_3 \approx 133$) ergibt 1° Offset etwa 2,3 rad/s. Das ist stabil und meist unkritisch, ein gut kalibrierter Nullpunkt hält es klein.

Soll auch die Raddrehzahl auf null, braucht die äußere Schleife einen I-Anteil auf $\dot\varphi$, also eine Rückführung des Radwinkels $\varphi$: Zustand $x = (\theta, \dot\theta, \varphi, \dot\varphi)$, in $A$ kommt nur $\dot\varphi$ als Ableitung von $\varphi$ hinzu, LQR liefert vier Verstärkungen.

## Das SimpleFOC-Original

Aus [`simplefoc_inverted_pendulim.ino`](https://github.com/simplefoc/Arduino-FOC-reaction-wheel-inverted-pendulum):

```cpp
// LQR controller u = k*x,  k = [40, 7, 0.3],  x = [pendulum angle, pendulum velocity, motor velocity]
float u = 40*p_angle + 7*p_vel + 0.3*m_vel;
```

- Zustand genau $(\theta, \dot\theta, \dot\varphi)$; $\dot\varphi$ aus `motor.shaftVelocity()`.
- Als „LQR“ bezeichnet, aber Modell, Gewichte und Herleitung fehlen im Repo. Ob die Werte berechnet oder von Hand eingestellt sind, ist offen.
- $u$ ist eine **Spannung** (Spannungs-Drehmoment-Modus), die Verstärkungen haben die Einheit V/rad bzw. V/(rad/s). Sie passen nur zu deren Motor, Rad und 12 V.
- Ausgang begrenzt auf 70 % der Spannungsgrenze.
- $|\theta| > 0{,}5$ rad: Aufschwingen mit 40 % Spannung gegen die Pendelbewegung, sonst Zustandsrückführung.
- Regelschleife ca. alle 25 ms (Arduino UNO), FOC-Schleife ca. 1 ms. Der STM32G431 schafft deutlich schneller.

## Gegen-EMK im Spannungsmodus

Im Spannungsmodus liefert der Motor näherungsweise

$$
\tau = \frac{k_t}{R}\,(U - k_e\,\dot\varphi).
$$

Der Term ist linear und lässt sich ins Modell aufnehmen. Er füllt die $\dot\varphi$-Spalte der Systemmatrix und wirkt wie eine viskose Dämpfung zwischen Rad und Pendel.

Größenordnung für den GM4108H-120T: Aus den Leerlaufdrehzahlen (500–1000 rpm bei 12 V) folgt $k_e \approx 0{,}1$–$0{,}2$ V/(rad/s). Bei 20 rad/s sind das 2–4 V Gegen-EMK bei rund 8 V nutzbarer Spannung. Dazu steigt $R$ um etwa 0,4 %/K mit der Temperatur. Vernachlässigen ist hier also nicht ratsam.

Möglichkeiten, von einfach bis gut:

1. **Im Modell berücksichtigen:** Spannung als Eingang, LQR mit $R$ und $k_e$.
2. **In der Firmware kompensieren:** `TorqueControlType::estimated_current` (SimpleFOC ≥ 2.4) mit `phase_resistance` und `KV_rating`.
3. **Echte Stromregelung:** `TorqueControlType::foc_current` mit den drei Shunts und den OPAMPs des STM32G4 auf dem B-G431B-ESC1. Das Moment ist dann weitgehend unabhängig von Gegen-EMK und Temperatur.

Plan: Mit Spannungsmodus starten, für die endgültige Version auf Stromregelung wechseln.

## Messwerte

| Größe | Wert | Messung |
|---|---|---|
| $m g l$ | 0,221 N·m ($m l$ = 0,0225 kg·m) | Waage, siehe unten (3. 12. 2026) |
| $I_p$ | ≈ 0,0022 kg·m² | Schwingungsdauer, siehe unten (3. 12. 2026) |
| $I_w$ | ≈ 0,00032 kg·m² (berechnet) | Rad 0,00030 kg·m² aus dem G-Code (siehe [`hardware/README.md`](hardware/README.md)), Motorrotor geschätzt 0,00002 kg·m² |
| $R$ | 4,8 Ω pro Phase | 9,6 Ω zwischen zwei Motoranschlüssen, siehe [`GM4108H-120T_specs.md`](hardware/datasheets/GM4108H-120T_specs.md) |

**$m g l$:** Pendel komplett (Arm, Motor, Rad, Encoder), Arm waagerecht, Motorende auf einer Küchenwaage aufgelegt, genau unter der Motorachse. Die Waage zeigt 225 g. Der Hebelarm ist der Abstand Pendelachse–Motorachse, laut [`swing_arm.FCStd`](hardware/mechanics/cad/swing_arm.FCStd) 100 mm. Damit $m g l = 0{,}225\ \text{kg} \cdot 9{,}81\ \text{m/s}^2 \cdot 0{,}100\ \text{m}$. $m$ und $l$ einzeln werden nicht gebraucht, nur das Produkt. Aufschwingen von unten nach oben braucht die Energie $2 m g l \approx 0{,}44$ J.

**$I_p$:** Motor aus, Pendel hängend auf etwa 60° anheben, loslassen und mit `pendulum-telemetry --csv` 20 s aufzeichnen (200 Hz). Auswertung:

1. Winkel = `pend_counts` · 360° / (4 · `pend_ppr`); Ruhelage (Mittelwert nach dem Ausschwingen, 0,18°) abziehen.
2. Aufwärts-Nulldurchgänge suchen, zwischen zwei Messpunkten linear interpoliert. Abstand zweier Durchgänge = eine Periode.
3. Mit `fly_counts` prüfen, ob das Rad mitdreht.

**Das Rad dreht mit:** Bei ausgeschaltetem Motor hält das Rastmoment des Gimbalmotors das Rad am Pendel fest, sobald die Ausschläge klein sind (hier ab etwa 6°: Radwinkel relativ zum Pendel konstant). Bei großen Ausschlägen rutscht es teilweise durch. Ein freies Rad gibt es also nicht; in der festgehaltenen Phase misst die Schwingung $I_p + I_w$. Die frühen Perioden (Rad teilweise frei) sind deshalb kürzer (0,646–0,656 s) und unbrauchbar.

Ausgewertet sind vier Perioden mit festgehaltenem Rad und Ausschlägen von 6° bis 2,5° (Streuung ±0,4 %), $T = 0{,}668$ s:

$$
I_p + I_w = \frac{m g l\,T^2}{4\pi^2} = \frac{0{,}2207 \cdot 0{,}4462}{39{,}48}\ \text{kg·m}^2 = 0{,}00249\ \text{kg·m}^2,
\qquad I_p \approx 0{,}00249 - 0{,}00032 \approx 0{,}0022\ \text{kg·m}^2 .
$$

Plausibel: Säße die ganze Masse an der Motorachse, wäre $I = m l \cdot 0{,}1\ \text{m} = 0{,}00225$ kg·m². Die Genauigkeit begrenzen $m g l$ (Waage, Auflagepunkt) und das nur berechnete $I_w$.

**Dämpfung:** Pro Periode bleiben etwa 77 % des Ausschlags, gegen Ende nimmt er gleichmäßig um etwa 1,2° pro Periode ab (trockene Reibung: Lager, Rastmoment, Kabel). Nach etwa 8 s steht das Pendel.

## Nächste Schritte

- Messen: $k_e$ (bzw. $k_t$); $I_w$ messen statt nur berechnen (Bench-Modus: Spannungssprung, Radbeschleunigung).
- Modell aufstellen, $K$ per LQR berechnen (Python, `scipy` oder `control`), Werte des Originals als Plausibilitätscheck.
