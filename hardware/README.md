# Hardware-Übersicht

Vorhandene Teile für das Inverted-Pendulum-Projekt (Stand: 2026-11-15).

## Elektronik und Antrieb

| # | Teil | Anzahl | Was es ist | Datenblatt / Doku |
|---|------|:-----:|------------|-------------------|
| 1 | iPower **GM4108H-120T** Gimbal Motor (RobotShop RB-Ifl-16) | 2 | BLDC-Gimbalmotor, 24N22P (11 Polpaare), 120 Windungen, ca. 11,1 Ω, Hohlwelle 8 mm ID, ca. 125 g | [RobotShop](https://eu.robotshop.com/products/ipower-gbm4108h-120t-gimbal-motor) · [iFlight](https://iflight-rc.eu/products/gm4108h-120t-gimbal-motor) · [Herstellerangaben (lokal)](datasheets/GM4108H-120T_specs.md) |
| 2 | ST **B-G431B-ESC1** | 2 | ESC-Discovery-Kit: STM32G431CB, Gate-Treiber L6387, MOSFETs STL180N6F7; FOC-fähig (ST Motor Control SDK, SimpleFOC) | [User Manual UM2516 (lokal)](datasheets/UM2516_B-G431B-ESC1_user_manual.pdf) · [MCU-Datenblatt STM32G431CB (lokal)](datasheets/STM32G431CB_datasheet.pdf) · [Schaltplan MB1419 C01 (lokal)](electronics/esc1_board_g431cbu6_c01/schematics/mb1419-g431cbu6-c01_schematic.pdf) · [Produktseite](https://www.st.com/en/evaluation-tools/b-g431b-esc1.html) |
| 3 | Same Sky (ex CUI) **AMT103-V** | 2 | Kapazitiver Inkremental-Encoder, A/B + Index, Auflösung per DIP-Schalter einstellbar, mit Hülsen für verschiedene Wellendurchmesser | [Datenblatt AMT10 (lokal)](datasheets/AMT10_datasheet.pdf) · [Original](https://www.sameskydevices.com/product/resource/amt10.pdf) · [Serienseite](https://www.sameskydevices.com/product/motion-and-control/rotary-encoders/incremental/modular/amt10-series) |
| 4 | Raspberry Pi **Pico W** (SC0918) | 1 | RP2040-Board (2× Cortex-M0+) mit 2,4-GHz-WLAN/Bluetooth | [Pico W Datenblatt (lokal)](datasheets/Pico-W_datasheet.pdf) · [RP2040 Datenblatt (lokal)](datasheets/RP2040_datasheet.pdf) · [Originale](https://datasheets.raspberrypi.com/) |
| 5 | ST **NUCLEO-F446RE** | 1 | Nucleo-64-Board mit STM32F446RE (Cortex-M4F, 180 MHz), ST-LINK on board, Arduino- und Morpho-Header | [User Manual UM1724 (lokal)](datasheets/UM1724_NUCLEO-64_user_manual.pdf) · [MCU-Datenblatt STM32F446RE (lokal)](datasheets/STM32F446RE_datasheet.pdf) · [Produktseite](https://www.st.com/en/evaluation-tools/nucleo-f446re.html) |
| 6 | DFRobot **SEN0373** BMX160 9-Achsen-Modul | 1 | IMU: Beschleunigung (±2…16 g), Gyro (±125…2000 °/s), Magnetometer; I²C (Default 0x68), 3,3–5,5 V | [DFRobot Wiki](https://wiki.dfrobot.com/BMX160_9_Axis_Sensor_Module_SKU_SEN0373) · [BMX160 Datenblatt (lokal)](datasheets/BMX160_datasheet.pdf) · [Quelle: SparkFun-Kopie](https://cdn.sparkfun.com/assets/2/2/8/7/d/BMX160_datasheet.pdf) · [Library](https://github.com/DFRobot/DFRobot_BMX160) |
| 7 | DFRobot **FIT0588** XT90-Steckerpaar | 1 | XT90 Stecker + Buchse, vergoldet, 40 A dauer / 90 A Spitze, für 10 AWG | [DFRobot Produktseite](https://www.dfrobot.com/product-1764.html) |
| 8 | Mechatronics Bearing Group **R4-2RS** | 5 | Rillenkugellager, beidseitig gedichtet, 1/4" (6,35 mm) ID × 5/8" (15,88 mm) AD × 4,98 mm breit | [DigiKey (Datenblatt dort verlinkt)](https://www.digikey.de/en/products/detail/mechatronics-bearing-group/R4-2RS/9608359) |

## Mechanik (3D-Druck)

Gedruckte Teile aus dem [SimpleFOC Reaction Wheel Pendulum](https://github.com/simplefoc/Arduino-FOC-reaction-wheel-inverted-pendulum/tree/master/CAD%20files) (MIT-Lizenz, © 2020 Antun Skuric, siehe [Lizenz](mechanics/stl/LICENSE-simplefoc-pendulum)). Im Original-Repo liegen dazu auch STEP- und SolidWorks-Dateien.

| # | Teil | Datei | Status | Hinweis |
|---|------|-------|--------|---------|
| 1 | Basis mit Lagersitzen | [bottom_swingup.STL](mechanics/stl/bottom_swingup.STL) | gedruckt | Wegen der Lager möglichst präzise drucken |
| 2 | Pendelarm (angepasst) | [swing_arm.stl](mechanics/stl/swing_arm.stl) · [FreeCAD-Quelle](mechanics/cad/swing_arm.FCStd) | gedruckt | Eigene Version des Original-`pendulum_arm`, ca. 132 × 47 × 12 mm |
| 3 | Schwungrad (Reaction Wheel) | [reaction_wheel.STL](mechanics/stl/reaction_wheel.STL) | gedruckt | Möglichst präzise drucken, sonst vibriert es |
| 4 | Kabelhalter (optional) | [cable_holder.STL](mechanics/stl/cable_holder.STL) | gedruckt | – |
| 5 | Pendelachse, hohl, Ø 6,35 mm (1/4") × 35 mm | [hollow_shaft_6.35mm.stl](mechanics/stl/hollow_shaft_6.35mm.stl) | gedruckt | Eigene Konstruktion, ersetzt das 8-mm-Alurohr. Passt in die R4-2RS-Lager |
| 6 | Pendelachse, hohl, Ø 6,6 mm × 35 mm | [hollow_shaft_6.6mm.stl](mechanics/stl/hollow_shaft_6.6mm.stl) | gedruckt | Variante mit Übermaß, z. B. als Ausgleich für Druckschrumpf |
| 7 | Achse mit Stützstruktur, ca. Ø 16,7 mm × 35 mm | [shaft_with_supports.stl](mechanics/stl/shaft_with_supports.stl) | gedruckt | Druckvariante der Achse, Stützen nach dem Druck entfernen |
| 8 | Basis mit Deckelverschraubung | [bottom_swingup_lid.stl](mechanics/stl/bottom_swingup_lid.stl) · [STEP](mechanics/cad/bottom_swingup_lid.step) | neu, nicht gedruckt | Wie Teil 1, zusätzlich zwei Bohrungen (12 und 6 Uhr) mit Sechskant-Muttertaschen von der Encoderseite; Lasche bei 12 Uhr |
| 9 | Lagerdeckel (Pendelseite), 1 mm | [bearing_lid.stl](mechanics/stl/bearing_lid.stl) · [STEP](mechanics/cad/bearing_lid.step) | neu, nicht gedruckt | Durchgangsbohrungen Ø 3,4 ohne Senkung, Schraubenkopf liegt auf dem Deckel auf. 2× M3 × 16 (z. B. Zylinderkopf ISO 7380/DIN 912) + 2× M3-Mutter. Öffnung Ø 11 lässt den Innenring frei |

| 10 | Schwungrad für GM4108H | [reaction_wheel_gm4108h.stl](mechanics/stl/reaction_wheel_gm4108h.stl) · [STEP](mechanics/cad/reaction_wheel_gm4108h.step) | neu, nicht gedruckt | Lochbild 4× M3 auf Lochkreis Ø 30 (90°), 4× M3 × 16 Senkkopf, 4 mm Einschraubtiefe im Rotor. Nabe 12 mm hoch, Mittelloch Ø 14 (Welle frei). Speichen und Kranz sind um 6 mm nach außen versetzt und schließen bündig mit der Nabe ab: Die Außenseite ist eine Ebene (Druckbett, keine Stützen nötig), 5 mm Luft zwischen Kranz und Schwingarm (Motor 23 mm hoch). Kranz wie im Original, gleiche Trägheit. [Ansicht](mechanics/cad/reaction_wheel_gm4108h_render.png) Erzeugt mit [reaction_wheel_gm4108h.py](mechanics/cad/reaction_wheel_gm4108h.py) |
| 11 | Schwungrad für GM4108H, schmale Speichen | [reaction_wheel_gm4108h_thin.stl](mechanics/stl/reaction_wheel_gm4108h_thin.stl) · [STEP](mechanics/cad/reaction_wheel_gm4108h_thin.step) | neu, nicht gedruckt | Variante von Teil 10 mit gleicher Nabe, Schrauben und Kranz, aber 4 gerade Speichen 6 mm breit × 5 mm dick (Ausrundung R4) statt der zwei breiten Flügel. Etwa 115 g statt 160 g (voll gefüllt), Trägheitsmoment −20 %, Trägheit pro Masse +11 %. Erzeugt mit [reaction_wheel_gm4108h_spokes.py](mechanics/cad/reaction_wheel_gm4108h_spokes.py) · [Ansicht](mechanics/cad/reaction_wheel_gm4108h_thin_render.png) |
| 12 | Schwungrad für GM4108H, konische Speichen | [reaction_wheel_gm4108h_tapered.stl](mechanics/stl/reaction_wheel_gm4108h_tapered.stl) · [STEP](mechanics/cad/reaction_wheel_gm4108h_tapered.step) | neu, nicht gedruckt | Wie Teil 11, Speichen werden nach außen breiter: 6 mm an der Nabe, 18 mm am Kranz, 5 mm dick. Kranz 8 mm statt 5 mm dick (innen Ø 144) und 26 statt 30 mm hoch, 9 mm Luft zum Schwingarm. Etwa 155 g (voll gefüllt), Trägheitsmoment 7601 g·cm² (+6 % gegenüber Teil 10). Gleiches Skript wie Teil 11 · [Ansicht](mechanics/cad/reaction_wheel_gm4108h_tapered_render.png) |

Teile 8 und 9 werden mit dem FreeCAD-Skript [bottom_swingup_lid.py](mechanics/cad/bottom_swingup_lid.py) aus der Original-STEP ([bottom_swingup.STEP](mechanics/cad/bottom_swingup.STEP)) erzeugt. Die Maße stehen als Parameter oben im Skript.

### Zubehör laut SimpleFOC-Design

| Teil | Anzahl | Bei uns vorhanden? |
|------|:-----:|--------------------|
| Kugellager 8 × 16 × 5 mm (688) | 3 | Ersetzt durch R4-2RS (6,35 × 15,88 × 4,98 mm), siehe Hinweise |
| Aluminiumrohr Ø 8 mm, 30 mm lang (Pendelachse) | 1 | Ersetzt durch gedruckte 1/4"-Achse (Teil 5) |
| Schrauben M3 × 10 mm | 7 | offen |
| Schrauben M4 × 50 mm + Muttern | 2 | offen |

## Hinweise

- **GM4108H:** Die Händlerseiten widersprechen sich bei der Leerlaufdrehzahl (RobotShop 1025–1089 rpm, iFlight 513–567 rpm). Ein offizielles Datenblatt von iFlight gibt es nicht. Die Angaben aus dem iFlight-Shop stehen in [GM4108H-120T_specs.md](datasheets/GM4108H-120T_specs.md). Den Wert besser selbst messen.
- **BMX160:** Ein offizielles Bosch-Datenblatt ist nicht mehr direkt verfügbar. Die verlinkte Kopie ist Rev. 1.1 (Mai 2018), Dokument BST-BMX160-DS000-11.
- **R4-2RS statt 688:** Die Achse ist auf die 1/4"-Bohrung der R4-2RS angepasst (gedruckt statt Alurohr). Die Basis ist die Originalversion mit Lagersitzen für 16 mm Außendurchmesser. Die R4-2RS sind mit 15,88 mm etwas kleiner und sitzen dadurch leicht locker. Beim Zusammenbau prüfen, ob sie spielfrei sitzen.
- **Motor-Lochbild:** Das Original nutzt eine ältere Version des GM4108 (Rotor: 2 Schrauben auf 15,5-mm-Quadrat). Der Pendelarm ist angepasst. Für das Schwungrad gibt es die angepasste Version (Teil 10) für den Rotor des GM4108H-120T (4× M3, Lochkreis Ø 30, gemessen).
- **Datenblätter lokal:** Alle verfügbaren PDFs liegen unter `datasheets/`. Der STM32G431CB ist der Mikrocontroller auf den B-G431B-ESC1-Boards. Für die Gimbalmotoren, den XT90-Stecker und das Lager gibt es keine herunterladbaren Datenblätter.
- **Schaltplan B-G431B-ESC1:** [mb1419-g431cbu6-c01_schematic.pdf](electronics/esc1_board_g431cbu6_c01/schematics/mb1419-g431cbu6-c01_schematic.pdf) (Board MB1419, Rev. C01). Seite 4: MCU und J3 (UART/PWM-Eingang). Seite 6: Sensing und J8 (Encoder/Hall). Seiten 8–9: Layout.
