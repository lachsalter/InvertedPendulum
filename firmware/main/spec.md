# Peripherals

Pin map for the NUCLEO-F446RE (STM32F446RE, LQFP64).

## Wiring diagram

```mermaid
%%{init: {"flowchart": {"curve": "step", "rankSpacing": 30}}}%%
flowchart LR
    PC["Host PC"]
    %% The empty lines make the Nucleo box tall, so every line meets it at a right angle.
    %% The &nbsp; line makes it wide, so each line leaves it close to its target's height
    %% and the bends of neighbouring lines (e.g. pendulum encoder and heartbeat LED) stay apart.
    NUC["&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;<br><br><br><br><br><br><br>NUCLEO-F446RE<br>STM32F446RE<br><br><br><br><br><br><br><br>"]
    ENCP["AMT103<br>pendulum encoder"]
    LED["Heartbeat LED"]
    IMU["BMX160 IMU"]
    PSU["12 V supply"]
    ESC["B-G431B-ESC1<br>motor controller"]
    ENCF["AMT103<br>flywheel encoder"]
    MOT["GM4108H-120T<br>flywheel motor"]

    PC <-->|"USB: ST-LINK VCP<br>USART2 PA2/PA3, 115200 Bd"| NUC
    NUC <-->|"5 V, GND<br>A/B/X → PA6/PA7/PB0<br>TIM3 CH1/CH2/CH3"| ENCP
    NUC -->|"PA0, TIM2_CH1"| LED
    NUC -.-|"I2C or SPI (open)"| IMU
    NUC <-->|"USART1, 1 Mbaud<br>PA9 TX → J3-4 (G431 PA15)<br>PA10 RX ← J3-2 (G431 PB3)"| ESC
    NUC <-->|"5 V, GND<br>A/B/X → PB6/PB7/PB8<br>TIM4 CH1/CH2/CH3"| ENCF
    PSU ==>|"12 V, GND"| ESC
    ESC ==>|"phases U/V/W"| MOT
    ENCF ---|"shaft"| MOT
    ENCF -->|"Y-cable: A/B/X → J8-1/2/3<br>GND → J8-5"| ESC
```

Thick lines carry motor power, thin lines signals (the encoders also get 5 V and GND from the Nucleo), dashed lines are still open. All GNDs are tied to a common ground. Pin details are in [Pinout](#pinout).

## Pinout

### Flywheel encoder (AMT103)

Resolution: DIP switch 0000 = 2048 PPR, 8192 counts per revolution (0.044°). PPR counts full A periods; TIM4 in encoder mode 3 counts all four edges per period (state width S = T/4 in the datasheet).

The encoder is read by both the Nucleo and the ESC's FOC, so its cable is a Y-cable: one branch to the Nucleo, one to the ESC's J8 solder pads (A/B/Z on G431 PB6/PB7/PB8, see the ESC schematic MB1419 C01, sheet 6).

| Type | Pins naming | Nucleo | ESC J8 |
| --- | --- | --- | --- |
| Power | 5V | 5V | - (do not connect J8-4) |
| Power | G | Common GND | J8-5 GND |
| Output | A | TIM4_CH1, PB6 (AF2) | J8-1 A+/H1 (G431 PB6) |
| Output | B | TIM4_CH2, PB7 (AF2) | J8-2 B+/H2 (G431 PB7) |
| Output | X | TIM4_CH3, PB8 (AF2) | J8-3 Z+/H3 (G431 PB8) |

### Pendulum encoder (AMT103)

Resolution: DIP switch 0000 = 2048 PPR, 8192 counts per revolution (0.044°).

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Power | 5V | 5V |
| Power | G | Common GND |
| Output | A | TIM3_CH1, PA6 (AF2) |
| Output | B | TIM3_CH2, PA7 (AF2) |
| Output | X | TIM3_CH3, PB0 (AF2) |

### Flywheel motor controller (B-G431B-ESC1)

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Power | 12V | 12V |
| Power | GND | Common GND |
| Output | UART2_TX (J3 pin 2, G431 PB3) | USART1_RX, PA10 (AF7) |
| Input | PWM pad (J3 pin 4, G431 PA15), used as UART2_RX | USART1_TX, PA9 (AF7) |
| - | UART2_RX (J3 pin 3, G431 PB4) | - (not connected: the ESC's ST-LINK virtual COM port drives it) |
| Input | J8-1 A+/H1 (G431 PB6) | Flywheel encoder A |
| Input | J8-2 B+/H2 (G431 PB7) | Flywheel encoder B |
| Input | J8-3 Z+/H3 (G431 PB8) | Flywheel encoder X (index) |
| Power | J8-4 5V (ESC output) | - (not connected) |
| Power | J8-5 GND | Common GND |

### Heartbeat LED

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Output | - | TIM2_CH1, PA0 (AF1) |

## Timers

| Timer | Width | Use | Mode |
| --- | --- | --- | --- |
| TIM2 | 32 bit | Heartbeat LED | CH1 output compare toggle, CC1 interrupt advances CCR1 |
| TIM3 | 16 bit | Pendulum encoder | Encoder mode 3 (x4) on CH1/CH2, CH3 input capture of the index |
| TIM4 | 16 bit | Flywheel encoder | Encoder mode 3 (x4) on CH1/CH2, CH3 input capture of the index |
| TIM5 | 32 bit | Microsecond timestamp | Free-running up-counter at 1 MHz, no pins |

## Host protocol

Binary frames between the F4 and the host PC over USART2 (Nucleo ST-LINK virtual COM port), 115200 Bd 8N1, in both directions: telemetry and log from the F4, commands from the PC. All multi-byte values are little-endian.

### Frame

| Offset | Size | Field | Description |
| --- | --- | --- | --- |
| 0 | 2 | sync | `0xA5 0x5A` |
| 2 | 1 | type | Frame type, see below |
| 3 | 1 | len | Payload length P in bytes (0..255) |
| 4 | 2 | seq | uint16, +1 per frame (all types), wraps; gaps mean lost frames |
| 6 | P | payload | Depends on type |
| 6+P | 2 | crc | CRC-16/CCITT-FALSE over bytes 2 .. 6+P-1 (type through payload) |

Overhead: 8 bytes per frame.

**CRC-16/CCITT-FALSE:** polynomial 0x1021, init 0xFFFF, no reflection, no final XOR. Check value for the ASCII string `123456789`: 0x29B1. Python: `binascii.crc_hqx(data, 0xFFFF)`.

**Receiver:** search for the sync word, read type/len/seq, wait for the payload and CRC, verify the CRC. On a mismatch, discard the frame and resume the search at the byte after the sync word. Unknown types are skipped using len. For types with a fixed payload length (all except the log), a header with a different len is a false sync and is rejected right away, without waiting for len bytes. The F4 parses the commands with the same rules (`firmware/common/packet.hpp`).

### Frame types

| Type | Direction | Name | Rate | Payload |
| --- | --- | --- | --- | --- |
| 0x01 | F4 → PC | (retired) | - | Telemetry v1, replaced by v2 |
| 0x02 | F4 → PC | Log | on event | ASCII text, no terminator |
| 0x03 | F4 → PC | (retired) | - | Telemetry v2 (encoders only, 200 Hz), replaced by v3; the host still decodes it for old recordings |
| 0x04 | F4 → PC | ESC status | 50 Hz | Relayed state of the flywheel ESC and link health, see below (19 bytes) |
| 0x05 | F4 → PC | Telemetry v3 | 100 Hz | Encoders and balance controller, see below (42 bytes) |
| 0x20 | PC → F4 | Set gains | command | k1..k4, see [Commands](#commands-pc--f4) (16 bytes) |
| 0x21 | PC → F4 | Arm | command | 0 disarm, 1 arm (1 byte) |
| 0x22 | PC → F4 | Zero | command | none (0 bytes) |

### Telemetry v3 (type 0x05)

One snapshot of a 1 kHz control step, every 10th step.

| Offset | Type | Field | Description |
| --- | --- | --- | --- |
| 0 | uint32 | t_us | TIM5 timestamp of the sample in µs, wraps after ~71.6 min |
| 4 | int32 | pend_counts | Pendulum encoder position in counts (x4), since power-up |
| 8 | int32 | fly_counts | Flywheel encoder position in counts (x4), since power-up |
| 12 | uint16 | pend_ppr | Pendulum encoder resolution in PPR (currently 2048) |
| 14 | uint16 | fly_ppr | Flywheel encoder resolution in PPR (currently 2048) |
| 16 | float32 | theta | Pendulum angle from upright in rad, wrapped to ±π; valid once zeroed (flag bit 2) |
| 20 | float32 | theta_dot | Pendulum speed in rad/s (20 ms window) |
| 24 | float32 | phi | Wheel angle relative to the pendulum in rad, 0 at the last capture |
| 28 | float32 | phi_dot | Wheel speed relative to the pendulum in rad/s (20 ms window) |
| 32 | float32 | tau | Torque command −K x in N·m (0 unless balancing) |
| 36 | float32 | u_q | Voltage setpoint sent to the ESC in V, after feed-forward and limit |
| 40 | uint8 | mode | 0 OFF, 1 ARMED, 2 BALANCING, see [Balance controller](#balance-controller) |
| 41 | uint8 | flags | bit 0: pendulum index seen, bit 1: flywheel index seen, bit 2: zeroed, bit 3: u_q saturated |

50 bytes per frame, 5 kB/s at 100 Hz. Counts per revolution: 4 x PPR from the frame, i.e. 8192 for both encoders at 2048 PPR, see [Pinout](#pinout). theta, phi and their speeds are in the controller's sign convention: both encoders count in the same direction (positive u_q turns the wheel negative).

### ESC status (type 0x04)

Relayed from the status frames the ESC sends to the F4 (see [`../esc/spec.md`](../esc/spec.md#protocol-f4--esc)), plus the health of that link as seen by the F4.

| Offset | Type | Field | Description |
| --- | --- | --- | --- |
| 0 | uint8 | esc_state | ESC state from its last status frame: BOOT 0, WAIT_HOST 1, ALIGN 2, IDLE 3, RUN 4, FAULT 5 |
| 1 | uint8 | esc_faults | ESC fault bits: 0 timeout, 1 overvoltage, 2 undervoltage, 3 overtemperature, 4 overcurrent, 5 encoder, 6 overspeed |
| 2 | uint8 | link | bit 0: link ok (status frame within the last 50 ms), bit 1: F4 sends enable |
| 3 | uint16 | vbus_mv | ESC bus voltage in mV |
| 5 | float32 | velocity | Flywheel speed from the ESC's encoder in rad/s |
| 9 | float32 | i_q | Measured q-axis current in A (0 until the ESC has current sensing) |
| 13 | uint32 | status_rx | Status frames received from the ESC since power-up |
| 17 | uint16 | link_errors | Frames on the ESC link rejected (CRC errors and false syncs) since power-up |

27 bytes per frame, 1.35 kB/s at 50 Hz. Together with the telemetry the host link carries about 6.4 kB/s, 55 % of 115200 Bd.

### Commands (PC → F4)

The F4 ignores the sequence number of commands and confirms them with a log line. Rejected commands are answered with a log line giving the reason.

| Type | Command | Payload | Effect |
| --- | --- | --- | --- |
| 0x20 | Set gains | 4 × float32: k1, k2, k3, k4 | New K for τ = −(k1 θ + k2 θ̇ + k3 φ + k4 φ̇), SI units (N·m/rad, N·m/(rad/s)). Applied in the next control step, also while balancing. Rejected if a value is not finite. Log: `gains k1 … k4 …`. |
| 0x21 | Arm | uint8: 0 disarm, 1 arm | Arm: needs the zero; requests an ESC fault reset, mode ARMED. Disarm: mode OFF, ESC disabled. |
| 0x22 | Zero | none | The pendulum hangs at rest: this position becomes θ = ±180°, upright is half a turn away. Only in mode OFF. Not stored: needed after every reset of the F4. |

The defaults (gains from `simulation/`, see [Balance controller](#balance-controller)) are compiled in, so the F4 balances without a PC connected once it is zeroed and armed. The host sends commands with `pendulum-telemetry --zero / --gains / --arm / --disarm` or the buttons of `pendulum-telemetry-gui`.

## Balance controller

`BalanceController` (`Core/Inc/balance_controller.hpp`) runs every millisecond, after the encoders are read. Model and design: [`control.md`](../../control.md) and [`simulation/`](../../simulation/README.md).

1. **State:** θ = pendulum counts − zero, wrapped to ±half a turn; φ = flywheel counts − reference at the last capture. θ̇ and φ̇ are count differences over 20 ms (moving average, resolution 0.04 rad/s, delay 10 ms; why 20 ms: simulation README, "Velocity window").
2. **Torque:** τ = −K x with x = (θ, θ̇, φ, φ̇). Default K (1 kHz, `pendulum-lqr --w-theta-deg 1 --w-phi 50`): −5.8832, −0.30644, −0.0018831, −0.0072725. With the default Bryson weights (−2.7372, −0.28594, −0.0063202, −0.0082646) it balanced but oscillated by ±1.7° at 0.5 Hz: a limit cycle from dry friction in the pivot (the simulation reproduces it with 5× the friction measured from the swing decay). The stiffer angle weight and the weaker wheel-position weight suppress it.
3. **Voltage** (motor model from [`measurements/README.md`](../../measurements/README.md)): v = τ / c + k_e φ̇ + u_0 · ramp(φ̇), with c = 0.033 N·m/V, k_e = 0.138 V/(rad/s), u_0 = 0.12 V; ramp(φ̇) = φ̇ / 0.5 rad/s, limited to ±1 (sign without chatter at standstill).
4. **Setpoint:** u_q = −v (positive u_q turns the wheel negative), limited to ±6 V, the ESC's voltage limit. Flag bit 3 when limited.
5. **Wind-up:** φ is limited to ±10 rad; beyond that the φ reference follows the wheel.

| Mode | ESC | Leaves when |
| --- | --- | --- |
| OFF (0) | enable = 0 | Arm command (only once zeroed) → ARMED |
| ARMED (1) | enable = 1, u_q = 0 V: the ESC aligns first if it has not yet, then runs at 0 V | ESC in RUN, \|θ\| < 8° and \|φ̇\| < 5 rad/s → BALANCING (φ reference set) |
| BALANCING (2) | enable = 1, u_q from the controller | \|θ\| > 25° → ARMED (fallen); u_q saturated for 0.5 s without a break → ARMED (released). Lifting it back into the capture range engages again. |

Any mode other than OFF goes to OFF when the ESC link is lost (no status for 50 ms) or the ESC reports FAULT (ignored for 100 ms after arming, while the fault reset is in flight).

**Procedure:** pendulum hanging at rest → Zero → Arm (the ESC aligns: the wheel turns briefly) → lift the pendulum towards upright and let go before it engages (within 8°): a hand still holding it after engagement uses up the wheel's speed range within about 0.1 s. At 0 V in ARMED, a turning wheel is braked by its short-circuited windings.

**Why 6 V, 3° and the release** (first tests, December 2026): with 3 V the wheel's speed range ends at about 21 rad/s, where the back-EMF cancels the whole voltage and the motor has no torque left. Engaging at up to 10° with a hand still holding the pendulum used that range up within 0.1 s: the hand took the reaction torque, the wheel ran at its limit, u_q stayed at −3 V and φ wound up to 800 rad, while the pendulum stood still at 0.2° by pivot friction. To slow the wheel, the controller first has to lean the pendulum, which needs torque it no longer had. The simulation (`hold_s`) reproduces this: at 6 V a hand may hold the pendulum about 100 ms after engaging at 3°, 200 ms at 1°; at 3 V about half that. A controller stuck in saturation now gives up after 0.5 s instead of spinning indefinitely.

## Notes

- **Clock:** internal HSI 16 MHz → PLL → 180 MHz (over-drive, 5 flash wait states), APB1 45 MHz (timers 90 MHz), APB2 90 MHz (timers 180 MHz). The Nucleo's HSE crystal (X3) is not populated. 180 MHz are needed for the 1 Mbaud ESC link: at the 16 MHz default the F4 had only 160 cycles per received byte and the ESC's status frames overran. Baud rates and timer prescalers are computed from the actual bus clocks at runtime.
- **5 V encoder signals:** the AMT103 runs on 5 V and its outputs reach about 4.2 V. All encoder pins (PA6, PA7, PB0, PB6, PB7, PB8) are 5 V tolerant (FT) per the F446 datasheet pin table, as long as they are not in analog mode.
- **TIM4 instead of TIM5 for the flywheel:** in this package TIM5 only exists on PA0-PA3, which collides with the heartbeat LED (PA0) and the Nucleo's virtual COM port (PA2/PA3). TIM4 is only available on PB6-PB9. TIM5 is still used, but only internally as the timestamp counter, without pins.
- **Open: BMX160 IMU interface.** The BMX160 supports I2C and SPI. I2C1 is out (PB6/PB7 taken by TIM4, PB8 by the flywheel index). Free options per the F446 datasheet, all pins FT:
  - I2C2: SCL PB10, SDA PC12 (AF4). PB11 is not bonded out in LQFP64.
  - I2C3: SCL PA8, SDA PC9 (AF4).
  - SPI2: SCK PB13, MISO PB14, MOSI PB15 (AF5), CS on any GPIO, e.g. PB12.
  - SPI3: SCK PC10, MISO PC11, MOSI PC12 (AF6), CS on any GPIO.
  - **References:** BMX160 datasheet Rev. 1.2 ([`hardware/datasheets/BMX160_datasheet.pdf`](../../hardware/datasheets/BMX160_datasheet.pdf)), module schematic ([`SEN0373_BMX160_module_schematic_v1.0.pdf`](../../hardware/datasheets/SEN0373_BMX160_module_schematic_v1.0.pdf)), DFRobot's Arduino driver as a reference for the init sequence ([`../third_party/DFRobot_BMX160/`](../third_party/DFRobot_BMX160/)). The SEN0373 module is wired for I2C (SDA/SCL through 2N7002 level shifters on the module), so I2C2 or I2C3 is the natural choice.
- **TIM3 and TIM4 are 16 bit:** `Encoder::update()` adds the signed 16-bit difference to the last read to a 32-bit position, so any PPR works, including ones that are not a power of two (e.g. 200 PPR). The only condition is that fewer than 32768 counts pass between two `update()` calls: `update()` runs every 1 ms, so at 2048 PPR (8192 counts per revolution) that allows 4 revolutions per call, i.e. 240000 rpm, far above the AMT103's 7500 rpm limit at this resolution.
- **ESC UART:** the ESC's USART2 RX line PB4 (J3-3) is also driven by the ST-LINK on the ESC's daughterboard (R23/R24). The ESC's normal build therefore receives on PA15 (J3-4, the unused drone PWM input, USART2_RX on AF7), and J3-3 stays unconnected. The daughterboard stays on for flashing and R23/R24 stay fitted; its ST-LINK only listens on the ESC's TX line PB3. USART2 on the F4 (PA2/PA3) stays free for the Nucleo's own virtual COM port.
- **Flywheel encoder Y-cable:** the ESC's FOC needs the flywheel encoder on its J8 pads, and the F4 reads it too, so both connect in parallel to the same AMT103 outputs (see [Flywheel encoder](#flywheel-encoder-amt103)).
  - **One supply only:** the encoder is powered from the Nucleo's 5 V, so it already runs on USB without 12 V. J8-4 (5V_ESC) stays unconnected, otherwise the ESC's 5 V regulator and the Nucleo's 5 V are tied together. GND goes to the Nucleo, the ESC (J8-5) and the encoder.
  - **ESC input circuit:** each J8 signal has 1.8 kΩ in series, a 10 kΩ pull-up to 3.3 V, a BAT30K Schottky clamp to 3.3 V and 10 pF. This limits the 5 V encoder signals to 3.3 V for the G431. Parts per channel: A R74/R71/D17/C67, B R75/R72/D18/C68, Z R77/R73/D19/C69.
  - **Our ESC: R75 is 1.5 kΩ.** The original 1.8 kΩ on channel B was lost and replaced with 1.5 kΩ. Do not replace it with a solder bridge, since then nothing limits the clamp current. Anything from about 1 kΩ to 2.2 kΩ works. Channel B then draws about 0.9 mA when high, and up to about 3.1 mA with the ESC unpowered.
  - **Encoder load:** the AMT103 outputs may source at most 2 mA. With the ESC running, high draws about (5 V - 3.3 V - 0.3 V) / 1.8 kΩ ≈ 0.8 mA through the clamp, low sinks the pull-up current of 3.3 V / 11.8 kΩ ≈ 0.3 mA. The Nucleo inputs are high impedance. The Nucleo still sees a clean 5 V level.
  - **ESC unpowered, Nucleo on:** each high output feeds up to (5 V - 0.3 V) / 1.8 kΩ ≈ 2.6 mA (channel B on our ESC with 1.5 kΩ: ≈ 3.1 mA) through the clamps into the ESC's unpowered 3.3 V rail, above the 2 mA rating. Probably harmless, but do not leave it like that for long: switch on the ESC soon after the Nucleo.
  - **ESC on, Nucleo off:** the pull-ups feed at most 0.3 mA per line into the unpowered encoder. Harmless, but the ESC sees no valid encoder signals, so the ESC firmware must keep the torque off and only do the electrical alignment after valid command frames from the Nucleo arrive.
  - **Split point:** close to the ESC, so the stub to J8 stays short. The index (X → J8-3) is wired too, so the ESC firmware can find an absolute zero.
- **ESC firmware and the F4 ↔ ESC protocol:** see [`../esc/spec.md`](../esc/spec.md).
