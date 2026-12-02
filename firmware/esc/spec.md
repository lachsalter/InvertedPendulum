# ESC firmware (B-G431B-ESC1)

Proposal for the firmware on the flywheel motor controller (STM32G431CB). Status: concept, nothing implemented yet. The main controller firmware and its pin map are in [`../main/spec.md`](../main/spec.md).

## Role

The NUCLEO-F446RE runs the balancing control law and computes a torque setpoint. The ESC turns that setpoint into motor torque with field-oriented control (FOC) and reports its state back. The ESC does not run a speed or position loop: the setpoint is a torque (q-axis current, or q-axis voltage in the first stage).

## Architecture

```
            ┌──────────────────────────── G431 ─────────────────────────────┐
 F4 ──UART──► Command interface ──► setpoint i_q*, enable                  │
 (J3)       │   frames, CRC, timeout          │                             │
            │        ▲                        ▼                             │
            │        │ status       ┌───── FOC loop (10–25 kHz) ─────┐      │
            │        └──────────────┤ angle → currents → PI →        │      │
            │                       │ voltage vector → SVPWM         │──► TIM1 ─► L6387 ─► U, V, W
 encoder ──J8──► TIM4 encoder ─────►│ (θ_el = 11·θ_mech − offset)    │      │
            │                       └────────────────────────────────┘      │
 shunts ────────► OPAMP1–3 + ADC ──────────────▲ (sampled in sync with PWM) │
 Vbus, NTC ─────► ADC ──► supervision                                       │
            └────────────────────────────────────────────────────────────────┘
```

### Building blocks

| Block | Function | Implementation |
| --- | --- | --- |
| Rotor angle | Flywheel encoder (AMT103) on a hardware timer in encoder mode, electrical angle θ_el = 11·θ_mech − offset | SimpleFOC `STM32HWEncoder` (or `Encoder`) |
| Phase currents | Three low-side shunts, amplified by the G4's OPAMP1–3, ADC sampled in sync with the PWM | SimpleFOC `LowsideCurrentSense` |
| FOC loop | Clarke/Park, PI on i_q (setpoint) and i_d (0), inverse Park, SVPWM to TIM1 with complementary outputs and dead time | SimpleFOC `loopFOC()` + `move()`, torque mode |
| Command interface | USART2 frames from the F4: enable + setpoint; one status frame back per command | own code |
| Supervision | State machine, command timeout, bus voltage, temperature, current limit | own code |

SimpleFOC provides the motor control part; the command interface and supervision are written for this project.

### Torque modes (in this order)

| Stage | SimpleFOC `torque_controller` | Setpoint unit | Needs |
| --- | --- | --- | --- |
| 1 | `voltage` | V | encoder |
| 2 | `estimated_current` | A | encoder, phase resistance, KV |
| 3 | `foc_current` | A | encoder, current sensing |

Stage 3 is the target: torque ≈ k_t · i_q, independent of speed (back-EMF) and winding temperature. See [`../../control.md`](../../control.md), "Gegen-EMK im Spannungsmodus".

## Pins (G431, from ST's schematic MB1419 C01)

| Function | Pins | Connector |
| --- | --- | --- |
| UART to the F4 | USART2: TX PB3, RX PB4 | J3 pin 2 (TX), pin 3 (RX), pin 5 GND |
| Encoder | A PB6, B PB7, Z PB8 (`A_HALL1..3` in the STM32duino variant) | J8-1/2/3, GND J8-5, J8-4 (5 V) not connected; Y-cable shared with the Nucleo, see [`../main/spec.md`](../main/spec.md#flywheel-encoder-amt103) |
| Phase PWM | TIM1: CH1 PA8 / CH1N PC13, CH2 PA9 / CH2N PA12, CH3 PA10 / CH3N PB15 | J7 (U, V, W) |
| Current sensing | OPAMP1–3 outputs (`A_OP1_OUT..A_OP3_OUT`), shunts 3 mΩ | - |
| Bus voltage | PA0, divider 10.389 | - |
| Temperature | PB14, NTC | - |
| Status LED | PC6 (red) | - |
| Programming | SWD: on-board ST-LINK (daughterboard USB) or J4 pads | - |

Unused here: the PWM input on J3 pin 4 (PA15), CAN (J1), and the potentiometer (PB12) and button (PC10) on the daughterboard.

## States

```
BOOT → WAIT_HOST → ALIGN → IDLE ⇄ RUN
                             ↑      │
                             └ FAULT ◄ (any fault, latched)
```

| State | Outputs | Leaves on |
| --- | --- | --- |
| BOOT | off | init done |
| WAIT_HOST | off | valid command frames from the Nucleo arrive. The encoder is powered from the Nucleo's 5 V, so without the Nucleo the ESC sees no valid encoder signals and must not align or apply torque |
| ALIGN | on | `initFOC()` done: encoder offset to electrical 0° found (the flywheel turns briefly and must be free) |
| IDLE | off | command with enable = 1 → RUN |
| RUN | on, torque = setpoint | enable = 0 → IDLE; fault → FAULT |
| FAULT | off | explicit reset command (and the fault cause gone) |

**Faults:** command timeout, bus over- or undervoltage, overtemperature, current limit exceeded, encoder error (no index pulse where expected).

**Command timeout:** no valid command frame for more than 50 ms → outputs off. The ESC never keeps running on the last setpoint (F4 crash, loose cable, F4 reset).

## Timing

| Task | Rate | Where |
| --- | --- | --- |
| FOC/current loop | 10–25 kHz | main loop (SimpleFOC default) or the ADC/timer interrupt |
| Command in, status out | ~1 kHz, the F4's control rate | UART interrupt + main loop |
| Supervision | ~100 Hz | main loop |

The G431 runs at 170 MHz with FPU and CORDIC, enough for 20 kHz FOC.

## Protocol F4 ↔ ESC (proposal)

Same framing as the host protocol in [`../main/spec.md`](../main/spec.md#host-protocol): sync `0xA5 0x5A` | type | len | seq | payload | CRC-16/CCITT-FALSE, little-endian. Type IDs 0x10–0x1F are reserved for this link so they cannot be confused with host frames.

**Baud rate:** 1 Mbaud, 8N1. Exact on both sides: F4 USART1 at 16 MHz (BRR = 16), G4 USART2 at 170 MHz (BRR = 170). A 1 kHz exchange (13 + 20 bytes per cycle) uses about a third of the link.

### Command (F4 → ESC, type 0x10)

| Offset | Type | Field | Description |
| --- | --- | --- | --- |
| 0 | uint8 | flags | bit 0: enable, bit 1: fault reset |
| 1 | float32 | setpoint | q-axis voltage in V (stage 1) or q-axis current in A (stages 2/3) |

5 bytes of payload, 13 bytes per frame.

### Status (ESC → F4, type 0x11)

Sent in reply to every valid command.

| Offset | Type | Field | Description |
| --- | --- | --- | --- |
| 0 | uint16 | cmd_seq | seq of the command this answers |
| 2 | uint8 | state | BOOT 0, WAIT_HOST 1, ALIGN 2, IDLE 3, RUN 4, FAULT 5 |
| 3 | uint8 | faults | bit 0 timeout, 1 overvoltage, 2 undervoltage, 3 overtemperature, 4 overcurrent, 5 encoder |
| 4 | float32 | i_q | measured q-axis current in A (0 before stage 3) |
| 8 | float32 | velocity | flywheel speed from the ESC's encoder in rad/s (cross-check; the F4 reads the encoder itself) |
| 12 | uint16 | vbus_mv | bus voltage in mV |

14 bytes of payload, 22 bytes per frame.

The protocol definitions (frame format, CRC, payload structs, type IDs) should exist once and be used by both firmwares, e.g. in `firmware/common/`, like the encoder PPR values that exist only once in the main firmware.

## Development steps

Starting point: the SimpleFOC open-loop test in `prototyping/esc_openloop_test` (PlatformIO, STM32duino, SimpleFOC 2.4.0; driver, PWM and Commander already work on this board).

1. Flywheel encoder on J8 via the Y-cable, read it in SimpleFOC, check the angle against the main firmware's telemetry.
2. `initFOC()` alignment, torque mode `voltage`, setpoint via Commander.
3. Measure phase resistance and KV, then `estimated_current`.
4. Current sensing, `foc_current`, tune the current PI loops.
5. Replace Commander with the binary protocol, add the state machine and supervision.
6. Counterpart in the main firmware: USART1 at 1 Mbaud, command per control cycle, status handling.

## Open decisions

- **Torque mode for the first balancing tests:** `voltage` (simpler) or wait for `foc_current`.
- **Shared protocol code:** location and build integration (the main firmware uses CubeMX/CMake, the ESC firmware PlatformIO).
- **Daughterboard:** remove R23/R24 or snap the daughterboard off before connecting J3 to the F4 (the ST-LINK's virtual COM port shares USART2), see [`../main/spec.md`](../main/spec.md).
- **Timeout value and command rate:** 50 ms / 1 kHz proposed.

Decided: the flywheel encoder goes to both controllers via a Y-cable (see [`../main/spec.md`](../main/spec.md)). The F4 reads the wheel speed directly, without the UART delay; the ESC's `velocity` in the status frame serves as a cross-check.
