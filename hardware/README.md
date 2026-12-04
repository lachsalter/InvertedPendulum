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
| 6 | DFRobot **SEN0373** BMX160 9-Achsen-Modul | 1 | IMU: Beschleunigung (±2…16 g), Gyro (±125…2000 °/s), Magnetometer; I²C (Default 0x68), 3,3–5,5 V | [DFRobot Wiki](https://wiki.dfrobot.com/BMX160_9_Axis_Sensor_Module_SKU_SEN0373) · [BMX160 Datenblatt Rev. 1.2](datasheets/BMX160_datasheet.pdf) · [Schaltplan Modul SEN0373 V1.0](datasheets/SEN0373_BMX160_module_schematic_v1.0.pdf) · [DFRobot-Library (lokal)](../firmware/third_party/DFRobot_BMX160/) · [GitHub](https://github.com/DFRobot/DFRobot_BMX160) |
| 7 | DFRobot **FIT0588** XT90-Steckerpaar | 1 | XT90 Stecker + Buchse, vergoldet, 40 A dauer / 90 A Spitze, für 10 AWG | [DFRobot Produktseite](https://www.dfrobot.com/product-1764.html) |
| 8 | Mechatronics Bearing Group **R4-2RS** | 5 | Rillenkugellager, beidseitig gedichtet, 1/4" (6,35 mm) ID × 5/8" (15,88 mm) AD × 4,98 mm breit | [DigiKey (Datenblatt dort verlinkt)](https://www.digikey.de/en/products/detail/mechatronics-bearing-group/R4-2RS/9608359) |

## UART-Verbindung ESC ↔ Nucleo

Nach einer Skizze von Chris. Der G4 (STM32G431 auf dem ESC) hat nur eine erreichbare UART, USART2. Ihre Empfangsleitung PB4 ist über R23 fest mit dem ST-LINK auf dem Daughterboard verbunden (F1, ein STM32F103, virtueller COM-Port zum PC). Deshalb empfängt der G4 im Normalbetrieb auf PA15, dem sonst ungenutzten PWM-Eingang an J3 Pin 4. R23/R24 bleiben bestückt, das Daughterboard bleibt dran (Flashen über USB).

```mermaid
flowchart LR
    subgraph ESC["B-G431B-ESC1"]
        subgraph MB["Mainboard"]
            G4["G4<br>STM32G431<br>USART2"]
            PB3(["PB3 · TX"])
            PB4(["PB4 · RX<br>Bench-Build"])
            PA15(["PA15 · RX<br>Normal-Build"])
            J32["J3-2"]
            J33["J3-3<br>frei"]
            J34["J3-4<br>PWM"]
            J35["J3-5<br>GND"]
        end
        subgraph DB["Daughterboard"]
            R23[["R23 · 0 Ω"]]
            R24[["R24 · 0 Ω"]]
            F1["F1<br>ST-LINK STM32F103<br>virtueller COM-Port zum PC"]
        end
    end
    subgraph NUC["NUCLEO-F446RE"]
        D2["D2 = PA10<br>USART1 RX"]
        D8["D8 = PA9<br>USART1 TX"]
        GNDN["GND"]
        F4["F4<br>STM32F446"]
    end

    G4 --- PB3
    G4 --- PB4
    G4 --- PA15
    PB3 --> J32 --> D2 --> F4
    PA15 ---|"◀"| J34 ---|"◀"| D8 ---|"◀"| F4
    PB4 --- J33
    J35 --- GNDN
    PB4 ---|"◀"| R23 ---|"◀ TX"| F1
    PB3 -->|"hört mit"| R24 -->|"RX"| F1
```

| Richtung | Weg | Betrieb |
|---|---|---|
| G4 → F4 | PB3 (TX) → J3-2 → D2 (PA10, USART1 RX) | immer. Der ST-LINK hört über R24 mit |
| F4 → G4 | D8 (PA9, USART1 TX) → J3-4 (PWM) → PA15 (RX) | Normal-Build, 1 Mbaud |
| PC → G4 | ST-LINK TX → R23 → PB4 (RX) | Bench-Build, Konsole mit 115200 Bd. PA15 wird dann ignoriert, das Kabel zum Nucleo darf stecken bleiben |

J3-3 (PB4) bleibt frei: Dort treibt der ST-LINK, ein zweiter Sender würde kollidieren. J3-1 (5 V) wird nicht angeschlossen. Details: [`firmware/esc/spec.md`](../firmware/esc/spec.md), [`firmware/main/spec.md`](../firmware/main/spec.md).

## Mechanik (3D-Druck)

Alle Teile sind eigene bzw. für unseren Aufbau angepasste Konstruktionen. Basis und Pendelarm sind aus den Teilen des [SimpleFOC Reaction Wheel Pendulum](https://github.com/simplefoc/Arduino-FOC-reaction-wheel-inverted-pendulum/tree/master/CAD%20files) abgeleitet (MIT-Lizenz, © 2020 Antun Skuric, siehe [Lizenz](mechanics/stl/LICENSE-simplefoc-pendulum)). Lagerdeckel und Schwungrad sind Neukonstruktionen; das Schwungrad übernimmt nur den Außendurchmesser Ø 160 des Originals.

| # | Teil | Datei | Hinweis |
|---|------|-------|---------|
| 1 | Basis mit Lagersitzen und Deckelverschraubung | [bottom_swingup_lid.stl](mechanics/stl/bottom_swingup_lid.stl) · [STEP](mechanics/cad/bottom_swingup_lid.step) | Original-Basis, zusätzlich zwei Bohrungen (12 und 6 Uhr) mit Sechskant-Muttertaschen von der Encoderseite; Lasche bei 12 Uhr. Lagersitz Ø 16,1 statt Ø 16,2 (passend zu R4-2RS). Wegen der Lager möglichst präzise drucken |
| 2 | Lagerdeckel (Pendelseite), 1 mm | [bearing_lid.stl](mechanics/stl/bearing_lid.stl) · [STEP](mechanics/cad/bearing_lid.step) | Durchgangsbohrungen Ø 3,4 ohne Senkung, Schraubenkopf liegt auf dem Deckel auf. 2× M3 × 16 (z. B. Zylinderkopf ISO 7380/DIN 912) + 2× M3-Mutter. Öffnung Ø 11 lässt den Innenring frei |
| 3 | Pendelarm mit BMX160-Halterung | [swing_arm_imu.stl](mechanics/stl/swing_arm_imu.stl) · [STEP](mechanics/cad/swing_arm_imu.step) | Maße des bisherigen Arms ([swing_arm.stl](mechanics/stl/swing_arm.stl), Original-`pendulum_arm` angepasst), oben über dem Motor eine Lasche für das BMX160-Modul (SEN0373, 20 × 12,5 mm). Das Modul liegt auf der Encoderseite flach auf der Armoberseite (seine Unterseite ist glatt), 1 mm außerhalb der Motorscheibe, mit der Stiftleiste nach oben (vom Motor weg); die Stiftleiste ragt frei über das Laschenende, Stifte können nach oben oder unten zeigen. Befestigung 2× M1 × 4 direkt ins Plastik: Kernlöcher Ø 1,0 mm, 8 mm tief. Platinenmitte 131 mm von der Pendelachse. Die Befestigungslöcher des AMT103 sind gegenüber dem alten Arm um 45° gedreht (jetzt auf (0, ±9,53)): Der Encoderstecker zeigt zum Steg, und 3 der 4 Motorschrauben bleiben bei montiertem Encoder zugänglich (vorher 2). Ca. 140 × 47 × 12 mm · [Ansicht](mechanics/cad/swing_arm_imu_render.png) |
| 4 | Schwungrad für GM4108H, konische Speichen | [reaction_wheel_gm4108h_tapered.stl](mechanics/stl/reaction_wheel_gm4108h_tapered.stl) · [STEP](mechanics/cad/reaction_wheel_gm4108h_tapered.step) | Lochbild 4× M3 auf Lochkreis Ø 30 (90°), 4× M3 × 16 Senkkopf, 4 mm Einschraubtiefe im Rotor. Nabe Ø 40, 12 mm hoch, Mittelloch Ø 14 (Welle frei). 4 Speichen, 5 mm dick, 6 mm breit an der Nabe und 18 mm am Kranz (Ausrundung R4). Kranz Ø 160, 8 mm dick, 26 mm hoch. Außenseite ist eine Ebene (Druckbett, keine Stützen nötig), 9 mm Luft zum Schwingarm (Motor 23 mm hoch). **Trägheitsmoment 2988 g·cm² (3,0 · 10⁻⁴ kg·m²), Masse 62 g**, berechnet aus dem G-Code des Drucks (PrusaSlicer, 0,15 mm, 2 Perimeter, 15 % Gyroid; 92 % davon stecken im Kranz). Voll gefüllt wären es 155 g und 7601 g·cm². Rotor des Motors und Schrauben sind nicht enthalten. Gemessen mit Rotor: 3180 g·cm² (3,18 · 10⁻⁴ kg·m², [Messungen](../measurements/README.md#radträgheit-iw-und-drehmomentkonstante-kt)) · [G-Code](mechanics/cad/reaction_wheel_gm4108h_tapered_0.15mm_PLA_MK3S_7h32m.gcode) · [Ansicht](mechanics/cad/reaction_wheel_gm4108h_tapered_render.png) |

Teile 1 und 2 werden mit dem FreeCAD-Skript [bottom_swingup_lid.py](mechanics/cad/bottom_swingup_lid.py) aus der Original-STEP ([bottom_swingup.STEP](mechanics/cad/bottom_swingup.STEP)) erzeugt. Dasselbe Skript erzeugt einen Testring mit der gleichen Lagerbohrung ([bearing_seat_test_ring.stl](mechanics/stl/bearing_seat_test_ring.stl), Ø 22 × 2 mm), um den Sitz eines R4-2RS vor dem Druck der ganzen Basis zu prüfen. Den Ring so ausrichten wie die Bohrung beim Basisdruck, da Bohrungen senkrecht und waagerecht unterschiedlich maßhaltig werden. Teil 3 erzeugt [swing_arm_imu.py](mechanics/cad/swing_arm_imu.py); der Arm ist darin aus Schnitten von `swing_arm.stl` nachgebaut, weil [swing_arm.FCStd](mechanics/cad/swing_arm.FCStd) kein gültiges Endobjekt mehr liefert. Teil 4 erzeugt [reaction_wheel_gm4108h_spokes.py](mechanics/cad/reaction_wheel_gm4108h_spokes.py). Das Trägheitsmoment aus dem G-Code berechnet [gcode_inertia.py](mechanics/cad/gcode_inertia.py): Jede Druckbahn zählt als Linie mit ihrer extrudierten Masse (Fluss M221 berücksichtigt); Skirt, Stützen und Anfangslinie werden ignoriert. Mit `--mass <g>` lässt sich das Ergebnis auf das gewogene Gewicht skalieren. Die Maße stehen jeweils als Parameter oben im Skript. Den Kabelhalter aus dem Original nutzen wir nicht, die Kabel sind mit Kabelbindern befestigt.

### Zubehör

| Teil | Anzahl | Hinweis |
|------|:-----:|---------|
| Kugellager R4-2RS (6,35 × 15,88 × 4,98 mm) | 3 | statt 688 im Original, siehe Hinweise |
| Messingrohr als Pendelachse | 1 | passend zur 1/4"-Bohrung der R4-2RS, statt 8-mm-Alurohr im Original |
| Schrauben M3 × 16 (z. B. Zylinderkopf) + M3-Muttern | 2 | Lagerdeckel (Teil 2) |
| Senkkopfschrauben M3 × 16 (ISO 10642) | 4 | Schwungrad am Rotor (Teil 4) |
| Schrauben M1 × 4 | 2 | BMX160-Modul am Pendelarm (Teil 3), direkt ins Plastik geschraubt |
| Kabelbinder | – | Kabelführung |

## Hinweise

- **GM4108H:** Die Händlerseiten widersprechen sich bei der Leerlaufdrehzahl (RobotShop 1025–1089 rpm, iFlight 513–567 rpm). Ein offizielles Datenblatt von iFlight gibt es nicht. Die Angaben aus dem iFlight-Shop stehen in [GM4108H-120T_specs.md](datasheets/GM4108H-120T_specs.md). Den Wert besser selbst messen.
- **BMX160:** Das Datenblatt ist Rev. 1.2 (15. Januar 2019), Dokument BST-BMX160-DS000-11. Laut [Modulschaltplan](datasheets/SEN0373_BMX160_module_schematic_v1.0.pdf) versorgt ein LDO ME6206A30 (3,0 V) den Sensor. SDA und SCL laufen über Pegelwandler (2N7002) mit 10-kΩ-Pull-ups auf beiden Seiten. Der I²C-Bus am Stecker hat also den Pegel der Modulversorgung VCC; an 3,3 V passt er direkt zu NUCLEO und Pico W.
- **R4-2RS statt 688:** Als Pendelachse dient ein Messingrohr in der 1/4"-Bohrung der R4-2RS statt des 8-mm-Alurohrs. Der Lagersitz der Basis ist von Ø 16,2 (Original, für 688 mit 16 mm Außendurchmesser) auf Ø 16,1 verkleinert (Ø 16,0 war im Testring sehr eng). Die R4-2RS haben 15,88 mm Außendurchmesser; im alten Sitz hatten sie spürbar Spiel, im neuen sollen sie spielfrei bzw. mit leichtem Presssitz sitzen. Der Wert steht als `R_BORE` in [bottom_swingup_lid.py](mechanics/cad/bottom_swingup_lid.py).
- **Motor-Lochbild:** Das Original nutzt eine ältere Version des GM4108 (Rotor: 2 Schrauben auf 15,5-mm-Quadrat). Der Pendelarm ist angepasst. Das Schwungrad (Teil 4) ist auf den Rotor des GM4108H-120T angepasst (4× M3, Lochkreis Ø 30, gemessen).
- **Datenblätter lokal:** Alle verfügbaren PDFs liegen unter `datasheets/`. Der STM32G431CB ist der Mikrocontroller auf den B-G431B-ESC1-Boards. Für die Gimbalmotoren, den XT90-Stecker und das Lager gibt es keine herunterladbaren Datenblätter.
- **Schaltplan B-G431B-ESC1:** [mb1419-g431cbu6-c01_schematic.pdf](electronics/esc1_board_g431cbu6_c01/schematics/mb1419-g431cbu6-c01_schematic.pdf) (Board MB1419, Rev. C01). Seite 4: MCU und J3 (UART/PWM-Eingang). Seite 6: Sensing und J8 (Encoder/Hall). Seiten 8–9: Layout.
