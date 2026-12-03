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

```math
\Large \begin{aligned}
\text{Pendel:}\quad & I_p\,\ddot\theta = m g l \sin(\theta - \theta_b) - \tau \\
\text{Rad:}\quad & I_w\,(\ddot\theta + \ddot\varphi) = \tau
\end{aligned}
```

Das Motormoment $\tau$ ist die Stellgröße und steht in beiden Gleichungen. Addiert man sie, fällt es heraus:

```math
\Large \dot L = m g l \sin(\theta - \theta_b), \qquad L = I_p\,\dot\theta + I_w\,(\dot\theta + \dot\varphi)
```

$L$ ist der Gesamtdrehimpuls von Pendel und Rad. Der Motor kann ihn nicht ändern, nur zwischen Pendel und Rad verschieben. Ändern kann ihn nur die Schwerkraft.

## Linearisiertes Zustandsraummodell

Um die obere Lage ($\sin x \approx x$), mit $a = m g l / I_p$ und Zustand $x = (\theta - \theta_b,\ \dot\theta,\ \dot\varphi)$:

```math
\Large \dot x =
\begin{pmatrix} 0 & 1 & 0 \\ a & 0 & 0 \\ -a & 0 & 0 \end{pmatrix} x +
\begin{pmatrix} 0 \\ -1/I_p \\ 1/I_w + 1/I_p \end{pmatrix} \tau
```

- Die $\dot\varphi$-Spalte ist null: Die Raddrehzahl wirkt (im Idealmodell) nicht auf das Pendel zurück.
- Die $\dot\varphi$-Zeile hängt von $\theta$ ab: Der Pendelwinkel wirkt auf das Rad. Die Kopplung läuft nur in diese Richtung.
- Der Radwinkel $\varphi$ selbst kommt nicht vor und wird zum Stabilisieren nicht gebraucht (nur, um auch die Raddrehzahl auf null zu regeln, siehe Restdrehzahl).

## Warum $\theta$ und $\dot\theta$ nicht reichen

Ein PD-Regler auf $\theta$ kann das Pendel stabilisieren, hält es aber am **Encoder-Nullpunkt**. Der fällt nie exakt mit $\theta_b$ zusammen (Encoder-Offset, Schwerpunkt, Kabel, Tischneigung). Das Pendel bei $\theta = 0$ ruhig zu halten ($\ddot\theta = 0$) braucht dann ein konstantes Moment

$$
\Large \tau = m g l \sin(-\theta_b) \neq 0,
$$

das nie das Vorzeichen wechselt. Nach der Radgleichung beschleunigt das Rad dadurch ständig, $\dot\varphi$ wächst linear. Irgendwann erreicht der Motor seine Drehzahlgrenze, liefert kein Netto-Moment mehr, und das Pendel fällt. Ein I-Anteil auf $\theta$ verschlimmert das, weil er das Pendel noch fester auf den falschen Nullpunkt zwingt.

$\ddot\theta = 0$ taugt nicht als Kriterium: Es gilt in jedem Winkel, solange der Motor die Schwerkraft gerade ausgleicht.

## Das Rad als Schwerkraftsensor

Hält man das Pendel ruhig ($\ddot\theta = 0$), folgt aus der Summengleichung:

```math
\Large I_w\,\ddot\varphi = m g l \sin(\theta - \theta_b)
```

Die Radbeschleunigung misst bei ruhendem Pendel direkt das Schwerkraftmoment, also den Abstand zum **wahren** Gleichgewichtspunkt. Encoder-Nullpunkt und Motormodell kommen darin nicht vor. Das funktioniert nur wegen der Kopplung: Dasselbe Moment, das das Pendel gegen die Schwerkraft hält, beschleunigt das Rad (actio = reactio). Säße der Motor am Tisch, ginge die Reaktion in den Tisch, und diese Information wäre verloren.

$\ddot\varphi = 0$ im Mittel heißt also: Pendel steht im Gleichgewichtspunkt. Zurückgeführt wird $\dot\varphi$ statt $\ddot\varphi$:

- $\ddot\varphi$ ist im Wesentlichen das eigene Stellsignal $\tau$ und als zweite Ableitung des Encoders stark verrauscht.
- $\dot\varphi$ ist das Integral davon. Die Rückführung von $\dot\varphi$ erzwingt im Mittel $\ddot\varphi = 0$ und begrenzt die Raddrehzahl. Auf null geht sie dabei nur ohne Encoder-Offset (siehe Restdrehzahl unten).

## Regelgesetz: Zustandsrückführung

```math
\Large u = \mathbf{K}\cdot \mathbf{x} = k_1\,\theta + k_2\,\dot\theta + k_3\,\dot\varphi
```

Das ist gleichwertig zu einer Kaskade:

```math
\Large \theta_\text{ref} = -\frac{k_3}{k_1}\,\dot\varphi \quad\text{(langsam)}, \qquad
u = k_1\,(\theta - \theta_\text{ref}) + k_2\,\dot\theta \quad\text{(schnell)}
```

Die äußere Schleife verschiebt den Sollwinkel, bis das Rad nicht mehr beschleunigt. So findet der Regler den wahren Gleichgewichtspunkt selbst. Die Kaskade ist leichter von Hand einzustellen; LQR berechnet $k_1$ bis $k_3$ gemeinsam aus dem Modell.

**Restdrehzahl:** Im stationären Zustand gilt $\ddot\varphi = 0$, also $\tau = 0$ und damit $\theta = \theta_b$. Mit $u = 0$ folgt daraus

```math
\Large \dot\varphi_\infty = -\frac{k_1}{k_3}\,\theta_b .
```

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

```math
\Large \tau = \frac{k_t}{R}\,(U - k_e\,\dot\varphi).
```

Der Term ist linear und lässt sich ins Modell aufnehmen. Er füllt die $\dot\varphi$-Spalte der Systemmatrix und wirkt wie eine viskose Dämpfung zwischen Rad und Pendel.

Größenordnung für den GM4108H-120T: Aus den Leerlaufdrehzahlen (500–1000 rpm bei 12 V) folgt $k_e \approx 0{,}1$–$0{,}2$ V/(rad/s). Bei 20 rad/s sind das 2–4 V Gegen-EMK bei rund 8 V nutzbarer Spannung. Dazu steigt $R$ um etwa 0,4 %/K mit der Temperatur. Vernachlässigen ist hier also nicht ratsam.

Möglichkeiten, von einfach bis gut:

1. **Im Modell berücksichtigen:** Spannung als Eingang, LQR mit $R$ und $k_e$.
2. **In der Firmware kompensieren:** `TorqueControlType::estimated_current` (SimpleFOC ≥ 2.4) mit `phase_resistance` und `KV_rating`.
3. **Echte Stromregelung:** `TorqueControlType::foc_current` mit den drei Shunts und den OPAMPs des STM32G4 auf dem B-G431B-ESC1. Das Moment ist dann weitgehend unabhängig von Gegen-EMK und Temperatur.

Plan: Mit Spannungsmodus starten, für die endgültige Version auf Stromregelung wechseln.

## Messwerte

Messverfahren, Begründung und Rohdaten: [`measurements/README.md`](measurements/README.md).

| Größe | Wert |
|---|---|
| $m g l$ | 0,221 N·m |
| $I_p$ | 0,00217 kg·m² ($J = I_p + I_w$ = 0,00249 kg·m²) |
| $I_w$ | 0,000318 kg·m² |
| $R$ | 4,8 Ω pro Phase |
| $k_e$ | 0,138 V/(rad/s) |
| $k_t$ | 0,158 N·m/A mit $R$ = 4,8 Ω (= 1,15 $k_e$, nicht 1,5 $k_e$) |
| $k_t / R$ | 0,033 N·m/V |
| Rastmoment | Totzone bei stehendem Rad: Bewegung ab 0,07 V, Losbrechen ab 0,25–0,4 V (≈ 4–9 mN·m), Rastungen 44 pro Umdrehung |

Motormodell im Spannungsmodus, $u_q$ = Sollwert der ESC-Firmware, $\dot\varphi$ = Raddrehzahl relativ zum Pendel:

$$
\Large \tau = 0{,}033\ \tfrac{\text{N·m}}{\text{V}} \cdot \bigl(u_q - 0{,}12\ \text{V} \cdot \operatorname{sign}\dot\varphi - 0{,}138\ \tfrac{\text{V}}{\text{rad/s}} \cdot \dot\varphi\bigr)
$$

Im Stillstand reicht die volle Spannung (6,7 V bei 12 V Versorgung) für etwa 0,22 N·m, also gerade $m g l$: Das Aufschwingen muss pumpen. Positives $u_q$ dreht das Rad in negativer Encoder-Richtung.

Das Modell gilt, solange das Rad dreht. Steht es oder wechselt es die Richtung, wirkt das Rastmoment als Totzone. Gegenmittel (kleine Grunddrehzahl des Rads, Totzonen- oder Totzeit-Kompensation) stehen in [`measurements/README.md`](measurements/README.md#rastmoment).

## Nächste Schritte

- Vorzeichen von Sollwert und Radrichtung zwischen ESC und Nucleo festlegen.
- Modell aufstellen, $K$ per LQR berechnen (Python, `scipy` oder `control`), Werte des Originals als Plausibilitätscheck.
