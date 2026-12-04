# Pendelwinkel θ aus der IMU

Ziel: Den Pendelwinkel $\theta$ und seine Geschwindigkeit $\dot\theta$ aus der IMU (BMX160 auf dem DFRobot-Modul SEN0373) bestimmen, ohne den Encoder an der Pendelachse. Der Encoder dient hier nur als Referenz, an der die IMU kalibriert und geprüft wird. Später soll die IMU Pendel messen, an deren Achse kein Encoder sitzt (zwei Achsen, $\theta_x$ und $\theta_y$).

Testaufbau: das Reaktionsrad-Pendel aus [`control.md`](control.md), IMU am Pendelende neben dem Motor. Das Pendel dreht nur um die feste Pendelachse, das Problem ist also eindimensional. Firmware und Datenweg: [`firmware/main/spec.md`, „IMU“](firmware/main/spec.md#imu). Auswertung: [`host/scripts/imu_theta.py`](host/scripts/imu_theta.py).

![Skizze: Pendel mit IMU am Pendelende, Koordinatensysteme und Einheiten](imu_theta.svg)

Ansicht entlang der Pendelachse, so dass $\boldsymbol n$ in die Zeichenebene zeigt; $\theta$ wächst dann im Uhrzeigersinn. O: Pendelachse, M: Motorachse mit Schwungrad, P: Sensor (IMU); rechts die Umgebung von P vergrößert. Der Einbauwinkel $\delta$ ist mit 55° gezeichnet (gemessen etwa 90°), der seitliche Versatz $p_t$ übertrieben.

## Größen

| Symbol | Bedeutung | Einheit |
|---|---|---|
| $\theta$ | Pendelwinkel von oben ($\theta = 0$ aufrecht, $\pm\pi$ hängend), positiv in Zählrichtung des Encoders | rad |
| $\boldsymbol\omega$ | Drehrate des Sensors in Sensorkoordinaten (Gyroskop) | rad/s |
| $\boldsymbol f$ | spezifische Kraft in Sensorkoordinaten (Beschleunigungssensor) | m/s² |
| $\boldsymbol n$ | Pendelachse in Sensorkoordinaten, so skaliert, dass $\boldsymbol n \cdot \boldsymbol\omega$ die Encoder-Drehrate ergibt | – |
| $b_g$ | Gyro-Bias um die Pendelachse | rad/s |
| $e_r,\ e_t$ | Pendelfeste Richtungen in der Schwingebene: $e_r$ entlang des Arms von der Achse weg, $e_t$ in Richtung wachsender $\theta$ | – |
| $p_r,\ p_t$ | Lage des Sensors relativ zur Pendelachse in $(e_r, e_t)$ (Hebelarm, seitlicher Versatz) | m |
| $\delta$ | Einbauwinkel der Sensorachsen in der Schwingebene | rad |
| $k$ | Skalenfaktor des Beschleunigungssensors | – |
| $b_u,\ b_v$ | Offsets des Beschleunigungssensors in der Schwingebene | m/s² |
| $\Delta t_\text{IMU}$ | Verzögerung der IMU-Werte gegenüber ihrem Zeitstempel | s |

## Was die Sensoren messen

- **Gyroskop:** Drehrate des Sensors um seine drei Achsen (Rechte-Hand-Regel). Bei fester Pendelachse ist das genau $\dot\theta$ entlang $\boldsymbol n$; die beiden anderen Komponenten sind nahezu null. Ein Einbau schräg zur Achse ändert daran nichts, er verteilt $\dot\theta$ nur auf mehrere Sensorachsen.
- **Beschleunigungssensor:** spezifische Kraft $\boldsymbol f = \boldsymbol a - \boldsymbol g$, also Beschleunigung in $z$-Richtung minus Schwerkraft. In Ruhe zeigt er $+g$ nach oben, im freien Fall null.

Übertragen werden die Rohwerte mit ihrem Messbereich (IMU-Frame, Typ 0x06), umgerechnet wird auf dem PC: $f = \text{raw}/32768 \cdot \text{fs}_g \cdot 9{,}80665$, $\omega = \text{raw}/32800 \cdot \text{fs}_\text{dps} \cdot \pi/180$.

## Kinematik am Pendelende

Bei fester Drehachse ist die Bewegung jedes Punkts des Pendels durch $\theta$, $\dot\theta$ und $\ddot\theta$ bestimmt. Ein Punkt bei $P = p_r e_r + p_t e_t$ erfährt die Bahnbeschleunigung $\ddot\theta\,(\boldsymbol n \times P)$ und die Zentripetalbeschleunigung $-\dot\theta^2 P$. In pendelfesten Koordinaten misst der Sensor daher

```math
\Large \begin{aligned}
f_r &= \phantom{-}g\cos\theta - \dot\theta^2 p_r - \ddot\theta\,p_t \\
f_t &= -g\sin\theta - \dot\theta^2 p_t + \ddot\theta\,p_r
\end{aligned}
```

Nur die Schwerkraftanteile hängen von $\theta$ ab. Der übliche Neigungswinkel aus dem Beschleunigungssensor, $\theta_\text{roh} = \operatorname{atan2}(-f_t,\ f_r)$, gilt nur in Ruhe. Am Pendelende ist er um etwa

```math
\Large \theta_\text{roh} - \theta \approx -\frac{p_r}{g}\,\ddot\theta
```

verfälscht. Mit $p_r$ = 135 mm und $\ddot\theta$ = 80 rad/s² (Stoß des Rads bei 6 V) sind das 1,1 rad. Ein frei fallendes Pendel mit der ganzen Masse am Sensor ($\ddot\theta = g\sin\theta / p_r$) zeigt sogar gar keine Neigung. Als Regelgröße ist $\theta_\text{roh}$ deshalb unbrauchbar.

**Kompensierter Beschleunigungswinkel:** Weil die Achse fest steht, lassen sich die Bewegungsterme herausrechnen. $\dot\theta$ liefert das Gyroskop, $\ddot\theta$ seine (tiefpassgefilterte) Ableitung:

```math
\Large \theta_\text{acc} = \operatorname{atan2}\bigl(\ddot\theta\,p_r - \dot\theta^2 p_t - f_t,\ \ f_r + \dot\theta^2 p_r + \ddot\theta\,p_t\bigr)
```

Das gilt über den ganzen Kreis, hängend wie aufrecht. Was bleibt, sind Rauschen, Vibrationen des Rads, Fehler in $\ddot\theta$ und in der Kalibrierung.

## Fusion: Komplementärfilter mit Bias-Schätzung

Das Gyroskop ist kurzfristig genau, driftet aber (Bias). $\theta_\text{acc}$ driftet nicht, ist aber verrauscht und bei schnellen Bewegungen ungenau. Der Komplementärfilter nimmt von jedem den guten Teil und schätzt den Bias mit:

```math
\Large \begin{aligned}
e &= \theta_\text{acc} - \hat\theta \\
\hat\theta &\mathrel{+}= \bigl(\dot\theta - \hat b + k_P\,e\bigr)\,\Delta t \\
\hat b &\mathrel{-}= k_I\,e\,\Delta t
\end{aligned}
\qquad k_P = 1/\tau,\quad k_I = k_P^2/4
```

$\dot\theta = \boldsymbol n \cdot \boldsymbol\omega - b_g$. Unterhalb von etwa $1/(2\pi\tau)$ folgt $\hat\theta$ dem Beschleunigungssensor, darüber dem Gyroskop; $k_I = k_P^2/4$ macht den Regelkreis aus $\hat\theta$ und $\hat b$ kritisch gedämpft. Das ist die stationäre Form eines Kalman-Filters mit den Zuständen Winkel und Bias. Integriert wird mit der Trapezregel: Bei 17 rad/s dreht sich das Pendel zwischen zwei Abtastwerten (100 Hz) um 10°, die Rechteckregel verdoppelte in der Simulation den Fehler. Übersteuerte Abtastwerte korrigieren nicht.

Der Schätzer ist kausal und nutzt nur die IMU, so wie er später auf dem F4 laufen würde. $\ddot\theta$ entsteht als Differenz aufeinanderfolgender Drehraten mit einem Tiefpass erster Ordnung (Standard 15 Hz).

## Kalibrierung gegen den Encoder

Die Unbekannten werden mit kleinsten Quadraten an den Encoder angepasst, statt sie auszumessen. Encoder und IMU haben denselben Zeitstempel (TIM5 der F4, µs).

1. **Drehachse grob:** Hauptachse der Gyro-Streuung, das Vorzeichen aus der Korrelation mit der Encoder-Drehrate (Encoder geglättet und mittig differenziert, damit ohne Verzögerung).
2. **Verzögerung $\Delta t_\text{IMU}$:** Kreuzkorrelation der Gyro-Drehrate mit der Encoder-Drehrate, ±40 ms in Schritten von 0,5 ms. Alle weiteren Schritte vergleichen den IMU-Wert mit dem Encoder zur Zeit Stempel minus $\Delta t_\text{IMU}$.
3. **Gyroskop**, linear in $\boldsymbol n$ und $b_g$: $\dot\theta_\text{Enc} = \boldsymbol n\cdot\boldsymbol\omega - b_g$. $\boldsymbol n$ enthält Achse, Vorzeichen und Skalenfehler.
4. **Beschleunigungssensor:** $\boldsymbol f$ wird auf zwei Achsen $u, v$ senkrecht zu $\boldsymbol n$ projiziert, mit $u \times v = \boldsymbol n$ (dieselbe Händigkeit wie $e_r \times e_t = \boldsymbol n$, sonst wäre eine Spiegelung nötig). Mit $(f_u, f_v) = k\,R(\delta)\,(f_r, f_t) + (b_u, b_v)$ und den Hilfsgrößen $c = k\cos\delta$, $s = k\sin\delta$, $Q = k\,R(\delta)\,(p_r, p_t)$ wird das Modell linear in sechs Unbekannten:

```math
\Large \begin{aligned}
f_u &= g\,(c\cos\theta + s\sin\theta) - \dot\theta^2 Q_1 - \ddot\theta\,Q_2 + b_u \\
f_v &= g\,(s\cos\theta - c\sin\theta) - \dot\theta^2 Q_2 + \ddot\theta\,Q_1 + b_v
\end{aligned}
```

$\theta$ kommt vom Encoder, $\dot\theta$ und $\ddot\theta$ vom kalibrierten Gyroskop (offline, mittig differenziert und geglättet). Danach $\delta = \operatorname{atan2}(s, c)$, $k = \sqrt{c^2+s^2}$, $(p_r, p_t) = R(-\delta)\,Q / k$.

Weil $\delta$ an den Encoder angepasst wird, übernimmt die IMU dessen Nullpunkt. Ein Fehler im Nullpunkt des Encoders steckt also auch in der IMU; die echte Senkrechte bleibt so oder so der Gleichgewichtspunkt $\theta_b$ aus [`control.md`](control.md).

**Was die Aufnahme dafür braucht:** einen großen Winkelbereich (sonst lassen sich $\delta$ und die Offsets nicht trennen) und Winkelbeschleunigung (sonst bleibt der Hebelarm unbestimmt). Das Skript warnt unter 90° Winkelbereich und unter 10 rad/s² Winkelbeschleunigung.

## Messbereiche und Abtastung

Ein Fall aus der oberen Lage erreicht $\dot\theta_\text{max} = \sqrt{4\,mgl/J}$ ≈ 18,8 rad/s ≈ 1080 °/s (gemessen 17,6 rad/s, Reibung) und am unteren Punkt $|f| \approx g + p_r\,\dot\theta^2$ ≈ 58 m/s² ≈ 5,9 g. Deshalb ±2000 °/s und ±8 g; mit ±1000 °/s und ±4 g würde beim Fallen übersteuert.

Abtastrate 400 Hz mit dem Filter OSR4 (−3 dB bei etwa 40 Hz Beschleunigung, 34 Hz Gyroskop), gelesen mit 100 Hz. Der Filter dämpft vor dem Lesen, und ein Wert ist beim Lesen höchstens 2,5 ms alt (bei 100 Hz Abtastrate bis 10 ms, nicht synchronisiert).

## Messung

1. Pendel hängend in Ruhe, in der GUI „Zero“, dann die GUI schließen (nur ein Programm kann den Port öffnen).
2. Aufnehmen, etwa 60 s:
   ```
   uv run pendulum-telemetry COM11 --csv tel.csv --imu-csv imu.csv --seconds 60
   ```
   Dabei etwa 10 s hängend still, eine langsame volle Umdrehung von Hand, Loslassen aus etwa 90°, dann aus der Nähe der oberen Lage.
3. Kalibrieren und auswerten:
   ```
   uv run python scripts/imu_theta.py tel.csv imu.csv --save calib.json --plot
   ```
4. Weitere Aufnahmen (etwa Balancieren mit Stößen) mit fester Kalibrierung auswerten, Filter variieren:
   ```
   uv run python scripts/imu_theta.py tel2.csv imu2.csv --calib calib.json --tau 0.5 --accel-lpf 15 --plot
   ```

Ohne „Zero“ nimmt das Skript an, dass die Aufnahme hängend in Ruhe beginnt ($\theta = \pi$).

**Auswertung:** Fehler $\hat\theta - \theta_\text{Enc}$ (auf ±180° gefaltet) als RMS und Maximum, getrennt nach Abschnitten: alles, nahe oben ($|\theta| < 20°$), Ruhe ($|\dot\theta| < 0{,}05$ rad/s), Bewegung ($|\dot\theta| > 1$ rad/s). Verglichen wird zur physikalischen Zeit der IMU-Werte (Stempel minus $\Delta t_\text{IMU}$); die Verzögerung selbst wird getrennt ausgewiesen. Die ersten 2 s bleiben außen vor, bis der Filter eingeschwungen ist.

**Prüfung des Skripts:** [`host/tests/test_imu_theta.py`](host/tests/test_imu_theta.py) simuliert eine Aufnahme mit bekannter Geometrie (schräg eingebauter Sensor, 105 mm Hebelarm, 4 ms Verzögerung, Bias, Rauschen, Quantisierung). Die Kalibrierung trifft die Verzögerung genau und den Hebelarm auf 2 mm; der Komplementärfilter erreicht 0,56° RMS bei Schwüngen bis 18 rad/s.

## Ergebnis (Aufnahme vom 4. 12. 2026)

60 s nach dem Ablauf oben, Pendel nicht genullt (Annahme: Start hängend). Dateien: `host/tel.csv`, `host/imu.csv`, Kalibrierung `host/calib.json`.

| Kalibrierung | Wert | Einordnung |
|---|---|---|
| Pendelachse | 10,5° neben der Sensorachse z | Modul etwa 10° verkippt eingebaut, wird herausgerechnet |
| $\lvert\boldsymbol n\rvert$ | 0,997 | Skalen von Gyroskop und Encoder stimmen auf 0,3 % überein |
| Gyro-Bias $b_g$ | +0,29 °/s | im Datenblattbereich (±3 °/s) |
| $\Delta t_\text{IMU}$ | 11 ms | mehr als erwartet (≤ 2,5 ms Alter plus Filter), siehe unten |
| Hebelarm $p_r$, $p_t$ | 135 mm, −1,8 mm | Sensor etwa 35 mm über der Motorachse (100 mm), fast auf der Mittellinie des Arms; mit dem Lineal zu bestätigen |
| Skala $k$ | 0,989 | 1,1 % Abweichung, im Datenblattbereich |
| Offsets $b_u$, $b_v$ | +0,06, +0,09 m/s² | klein |
| Restfehler | Gyro 0,029 rad/s, Beschl. 0,24 m/s² RMS | Simulation 0,05 m/s²: Vibration, Kabel, Modellfehler |

Fehler gegen den Encoder in Grad, RMS / Maximum:

| Abschnitt | nur Gyro | Beschl. roh | Beschl. kompensiert | **fusioniert** ($\tau$ = 0,5 s) |
|---|---|---|---|---|
| alles | 1,50 / 4,74 | 22,35 / 175,16 | 2,55 / 26,65 | **0,54 / 2,18** |
| nahe oben, $\lvert\theta\rvert < 20°$ | 1,79 / 2,78 | 1,79 / 16,17 | 0,99 / 5,55 | **0,28 / 0,80** |
| Ruhe, $\lvert\dot\theta\rvert < 0{,}05$ rad/s | 1,01 / 4,66 | 3,63 / 83,87 | 0,31 / 4,34 | **0,19 / 1,10** |
| Bewegung, $\lvert\dot\theta\rvert > 1$ rad/s | 1,10 / 4,35 | 37,43 / 175,16 | 4,53 / 26,65 | **0,79 / 2,18** |

Die Kompensation verringert den Fehler des Beschleunigungssensors etwa um den Faktor 10, erst die Fusion bringt ihn unter ein Grad. Das Ergebnis entspricht der Simulation.

## Auf dem F4

Die Firmware rechnet denselben Schätzer bei jedem IMU-Wert (100 Hz): `ImuTheta` in [`firmware/main/Core/Inc/imu_theta.hpp`](firmware/main/Core/Inc/imu_theta.hpp), Ergebnis im IMU-Winkel-Frame (Typ 0x07: fusionierter Winkel, Gyro-Drehrate, kompensierter Beschleunigungswinkel, Bias-Schätzung). Die Kalibrierung ist einkompiliert (`IMU_THETA_CONFIG` in `app.cpp`); den Block erzeugt das Skript aus der gespeicherten Kalibrierung:

```
uv run python scripts/imu_theta.py tel.csv imu.csv --calib calib.json --tau 0.5 --accel-lpf 15 --cpp
```

Gegen das Python-Skript geprüft: auf dem PC kompiliert und mit der Balancier-Aufnahme gefüttert, weicht der fusionierte Winkel höchstens 0,0001° ab (float statt double). Die GUI zeigt den Winkel vom Encoder und den von der IMU live übereinander, dazu ihre Differenz und die Drehraten. Die Differenz wird zu den Zeitstempeln der IMU gebildet, enthält also die Verzögerung von etwa 11 ms. Der Regler nutzt den IMU-Winkel noch nicht.

Für den zusätzlichen Frame wurde die Baudrate zum PC von 115200 auf 230400 Bd verdoppelt (Auslastung 55 % statt 110 %).

## Grenzen und offene Punkte

- **Verzögerung 11 ms:** In der Tabelle herausgerechnet. Ein Regler sieht zusätzlich etwa $\Delta t_\text{IMU}\cdot\dot\theta$: beim Balancieren ($|\dot\theta| < 1$ rad/s) höchstens 0,6°, in schnellen Schwüngen etwa 10°. Zum Vergleich: $\dot\theta$ aus dem Encoder (20-ms-Fenster) ist 10 ms verzögert. Verkleinern ließe sie sich mit dem normalen Filter bei 400 Hz und Lesen mit 400 Hz auf dem F4 (zum PC weiter 100 Hz); vor dem Einsatz im Regler messen.
- **Abschnitt „Ruhe“:** wählt auch die Umkehrpunkte der Schwünge ($\dot\theta = 0$, $\ddot\theta$ maximal) und zeigt dort große Maxima des rohen Beschleunigungswinkels. Besser: Ruhe erst, wenn das Pendel eine Weile stillsteht.
- **Balancieren fehlt:** Diese Aufnahme enthält oben nur langsame Durchgänge und das Loslassen. Die eigentliche Prüfung ist Balancieren mit Stößen, ausgewertet mit fester Kalibrierung.
- **Nullpunkt:** nächste Aufnahmen genullt, damit $\theta$ nicht von der Annahme „Start hängend“ abhängt.
- **Am Pendelende:** Vibrationen des Rads direkt neben dem Sensor (Spektrum der Aufnahmen prüfen), Kabel zur Spitze (Reibung, Zug am Sensor; nahe der Achse entlasten).
- **Zwei Achsen:** Für ein Pendel mit $\theta_x$ und $\theta_y$ gilt dieselbe Idee, aber mit voller Lageschätzung (Quaternion oder Euler-Raten statt einer festen Achse) und Kompensation über $\boldsymbol\alpha\times P + \boldsymbol\omega\times(\boldsymbol\omega\times P)$ bei bekanntem Drehpunkt.
