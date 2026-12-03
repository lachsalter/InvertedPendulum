# ESC firmware (B-G431B-ESC1)

Firmware for the flywheel motor controller (STM32G431CB). Status: in progress, see [Implementation status](#implementation-status). The main controller firmware and its pin map are in [`../main/spec.md`](../main/spec.md).

Structure as in the main firmware: STM32CubeMX-generated CMake project (`esc.ioc`: pins, 170 MHz clock), application in C++ at register level, called via `run_app()` from CubeMX's `main.c`.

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
| Rotor angle | Flywheel encoder (AMT103) on TIM4 in encoder mode, counter wraps at one revolution, electrical angle θ_el = 11·θ_mech − offset | `RotorEncoder` |
| PWM | TIM1 centre-aligned, complementary outputs, 25 kHz, dead time 800 ns, all transistors off when disabled | `Pwm3` |
| Phase currents | Three low-side shunts, OPAMP1–3 in PGA mode (gain 16, internal output), ADC injected conversions triggered by TIM1 at the counter valley | planned (step 4) |
| FOC loop | Electrical angle, (later: Clarke/Park, PI on i_q and i_d), voltage vector, inverse Park, min-max injection (SVPWM) | `MotorController` (TIM1 update interrupt), `foc::voltage_to_duty` |
| Supervision | State machine, alignment, bus voltage, temperature, speed cutoff, (later: command timeout, current limit) | `MotorController::service`, `AnalogMonitor` |
| Command interface | USART2 frames from the F4: enable + setpoint; one status frame back per command | planned (step 6) |
| Bench console | Text commands and monitor lines over the ST-LINK virtual COM port | `BenchConsole` (bench build) |

All parts are own C++ code; `ring_buffer.hpp`, `irq_dispatcher` and `UARTCom` are reused from ring_box/the main firmware with the G4 register names (`hw.hpp` holds the chip-specific helpers).

### Torque modes (in this order)

| Stage | Mode | Setpoint unit | Needs |
| --- | --- | --- | --- |
| 1 | voltage (q-axis voltage) | V | encoder |
| 2 | estimated current (voltage from i·R plus back-EMF) | A | encoder, phase resistance, KV |
| 3 | current (PI on measured i_q, i_d) | A | encoder, current sensing |

Stage 3 is the target: torque ≈ k_t · i_q, independent of speed (back-EMF) and winding temperature. See [`../../control.md`](../../control.md), "Gegen-EMK im Spannungsmodus".

## Pins (G431, from ST's schematic MB1419 C01)

| Function | Pins | Connector |
| --- | --- | --- |
| UART to the F4 | USART2: TX PB3, RX PB4 | J3 pin 2 (TX), pin 3 (RX), pin 5 GND |
| Encoder | TIM4 (AF2): A PB6, B PB7, Z PB8 | J8-1/2/3, GND J8-5, J8-4 (5 V) not connected; Y-cable shared with the Nucleo, see [`../main/spec.md`](../main/spec.md#flywheel-encoder-amt103) |
| Phase PWM | TIM1: CH1 PA8 / CH1N PC13, CH2 PA9 / CH2N PA12, CH3 PA10 / CH3N PB15 (AF6, PC13/PB15 AF4), gate inputs active high | J7 (U, V, W) |
| Current sensing | OPAMP1 PA1/PA3 (U), OPAMP2 PA7/PA5 (V), OPAMP3 PB0/PB2 (W), PGA gain 16 with IO0 bias, output internal to the ADC; shunts 3 mΩ, input attenuation 0.571 (effective gain 9.14), offset 2.057 V | - |
| Bus voltage | PA0 (ADC1_IN1), divider 10.389 | - |
| Temperature | PB14 (ADC1_IN5), NTC network: 1.4 V at 25 °C, 19 mV/°C | - |
| Clock | HSE 8 MHz crystal (PF0/PF1), PLL to 170 MHz | - |
| Status LED | PC6 (red) | - |
| Programming | SWD: on-board ST-LINK (daughterboard USB) or J4 pads | - |

Unused here: the PWM input on J3 pin 4 (PA15), CAN (J1), and the potentiometer (PB12) and button (PC10) on the daughterboard.

Board values (dead time, current-sensing network, NTC, clock) are from ST's board description for the Motor Control SDK (`MC_SDK_6.4.2/.../STMCWB/assets/hardware/board/inverter/B-G431B-ESC1.json`). The pin assignment is in `esc.ioc`.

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
| ALIGN | on | alignment done (the flywheel turns briefly and must be free), see below |
| IDLE | off | command with enable = 1 → RUN |
| RUN | on, torque = setpoint | enable = 0 → IDLE; fault → FAULT |
| FAULT | off | explicit reset command (and the fault cause gone) |

**Faults:** command timeout, bus over- or undervoltage, overtemperature, current limit exceeded, encoder error, overspeed (speed cutoff).

**Alignment** (2 V on the d-axis, capped by the voltage limit, about 3.2 s):

1. Ramp up at electrical 0 (0.3 s): the rotor's d-axis moves to the field.
2. Turn the field one electrical revolution forward (1 s), then back (1 s), open loop.
3. Hold at electrical 0 (0.5 s), store the encoder count as the zero, ramp down.

The forward sweep doubles as the encoder check: one electrical revolution must move the encoder by cpr / pole pairs (8192 / 11 ≈ 745 counts), within ±50 %. Otherwise FAULT (encoder): no signals, wrong PPR or wrong pole pair count. Its sign gives the counting direction. This replaces checking the signal levels, which cannot tell a missing encoder: the ESC's J8 pull-ups hold the lines high without one.

The bench build has a reduced state machine without WAIT_HOST, see [Bench mode](#bench-mode).

**Command timeout:** no valid command frame for more than 50 ms → outputs off. The ESC never keeps running on the last setpoint (F4 crash, loose cable, F4 reset).

## Timing

| Task | Rate | Where |
| --- | --- | --- |
| FOC loop | 25 kHz, once per PWM period | TIM1 update interrupt (counter valley), priority 1 |
| Command in, status out | ~1 kHz, the F4's control rate | UART interrupt (priority 3) + main loop |
| Speed, limits, supervision | 1 kHz | main loop (SysTick) |
| Bus voltage, temperature | 100 Hz | main loop |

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
| 3 | uint8 | faults | bit 0 timeout, 1 overvoltage, 2 undervoltage, 3 overtemperature, 4 overcurrent, 5 encoder, 6 overspeed |
| 4 | float32 | i_q | measured q-axis current in A (0 before stage 3) |
| 8 | float32 | velocity | flywheel speed from the ESC's encoder in rad/s (cross-check; the F4 reads the encoder itself) |
| 12 | uint16 | vbus_mv | bus voltage in mV |

14 bytes of payload, 22 bytes per frame.

The protocol definitions (frame format, CRC, payload structs, type IDs) should exist once and be used by both firmwares, e.g. in `firmware/common/`, like the encoder PPR values that exist only once in the main firmware.

## Bench mode

Build variant for testing the ESC in isolation: step the motor with a voltage or current setpoint, watch the reaction on the hanging pendulum, and scope the phases. It differs from normal operation only in where the setpoint comes from; the torque control path (FOC loop, current sensing, torque modes) is the same, so the tests exercise the code that runs on the pendulum later. There is no speed controller.

**Activation:** CMake option `BENCH_MODE` (see [Build and flash](#build-and-flash)). The bench build ignores F4 frames, the normal build has no console, so bench mode cannot be active on the pendulum by accident.

**Setup:**

```
 PC ── USB ── ESC daughterboard (ST-LINK virtual COM port) ── console 115200 8N1, monitoring
 PC ── USB ── Nucleo ── telemetry GUI: pendulum angle, flywheel speed (main firmware, unchanged)
              Nucleo 5 V ── Y-cable ── flywheel encoder ── ESC J8
 J3 (ESC ↔ F4 UART): not connected
 Scope: U, V, W against ESC GND (10x probes, ground clip on GND only)
```

J3 stays disconnected: the ST-LINK's virtual COM port shares USART2 with J3 (R23/R24 fitted), and the F4's USART1 TX idles high.

**States:**

```
BOOT → IDLE ⇄ RUN (step)
         │ ↑
'A': ALIGN ┘  (once, before the first step; checks the encoder)
any limit or fault → FAULT ('X' clears it)
```

WAIT_HOST is skipped. Torque is only possible after a successful alignment, whose sweep fails without valid encoder signals (Nucleo off), see [States](#states).

**Commands** (text over the virtual COM port, one per line, case-insensitive):

| Command | Effect |
| --- | --- |
| `A` | Run the alignment; the wheel moves briefly |
| `MV` / `MC` | Torque mode voltage / current (only in IDLE; current: not implemented yet) |
| `S<value> <ms>` | Step: setpoint in V or A for 1..10000 ms, then back to 0. Example: `S2 1500` |
| `X` | Stop immediately: setpoint 0, outputs off; also clears a fault |
| `L`, `LV<v>`, `LW<rad/s>` | Show limits; set the voltage limit (cap 6 V) or the speed cutoff (cap 150 rad/s) |
| `?` | Status: state, torque mode, alignment, faults, limits, bus voltage, temperature, speed |
| `H` | Help |

The automatic return to 0 after the step time replaces the command timeout of the F4 link: nothing keeps running because a stop command was forgotten.

**Limits:**

- Voltage limit (voltage mode, default 3 V) and current limit (current mode), hard-capped.
- Speed cutoff (default 100 rad/s): above |ω_max| the step is aborted and the ESC goes to FAULT. This is a safety limit, not a controller; a current step accelerates the wheel until friction or the voltage limit stops it, unloaded up to several hundred rpm.
- Bus over- and undervoltage, overtemperature, as in normal operation.

**Monitoring:** while a step or the alignment runs, the console streams CSV lines at 50 Hz after a header line: `M,<t_ms>,<setpoint>,<u_q V>,<speed rad/s>,<angle rad>,<vbus V>` (i_q and i_d follow with the current sensing). The Nucleo's telemetry GUI shows the pendulum angle and the flywheel speed in parallel.

**What the step tests deliver** (model parameters for the control law, see [`../../control.md`](../../control.md)):

| Test | Result |
| --- | --- |
| Voltage step | Wheel settles at a constant speed (back-EMF and friction balance the voltage): k_e, wheel inertia I_w, mechanical time constant |
| Current step | Constant torque until friction or the voltage limit: k_t, friction, linearity of torque in current (several amplitudes) |
| Pendulum deflection | Reaction torque on the hanging pendulum, quasi-static: τ ≈ m·g·l·sin θ; with the wheel acceleration α from the telemetry, I_w = τ / α |

## Build and flash

From `firmware/esc/`, with the STM32CubeCLT tools (CMake, Ninja, arm-none-eabi-gcc) on the path:

```
cmake --preset Debug                                   # normal build (once)
cmake --build --preset Debug                           # -> build/Debug/esc.elf

cmake --preset Debug -B build/DebugBench -DBENCH_MODE=ON   # bench build (once)
cmake --build build/DebugBench                         # -> build/DebugBench/esc.elf

STM32_Programmer_CLI -c port=SWD -w build/DebugBench/esc.elf -v -rst
```

With the Nucleo also connected, select the ESC's ST-LINK with `sn=<serial>` (`STM32_Programmer_CLI -l st-link` lists them). After changing `esc.ioc`, regenerate the code with CubeMX ("Generate Code"); the hooks in `main.c` sit in USER CODE blocks and survive.

## Development steps

1. Flywheel encoder on J8 via the Y-cable, check the angle against the main firmware's telemetry.
2. Alignment, torque mode voltage.
3. Measure phase resistance and KV, then estimated current.
4. Current sensing, current mode, tune the current PI loops.
5. Bench mode (`BENCH_MODE`): step commands, limits, monitoring. Step tests for k_e, k_t, I_w and friction, phases on the scope.
6. Normal build: binary protocol with the F4, command timeout.
7. Counterpart in the main firmware: USART1 at 1 Mbaud, command per control cycle, status handling.

## Implementation status

| Step | Status |
| --- | --- |
| 1, 2 | Implemented and working on the hardware (encoder, PWM, alignment, voltage mode) |
| 5 | Console, steps, limits and monitoring implemented for voltage mode, working on the hardware |
| 3, 4 | Open (current mode answers "not implemented") |
| 6, 7 | Open (normal build stays in WAIT_HOST with outputs off) |

First hardware test, in this order: bench build, ESC on USB only (no 12 V): `?` shows the state and encoder; Nucleo on (encoder powered), turn the wheel: angle in `?` follows; then 12 V (current-limited supply, wheel free): `A`, then small steps (`S1 1000`), phases on the scope.

## Open decisions

- **Torque mode for the first balancing tests:** `voltage` (simpler) or wait for `foc_current`.
- **Shared protocol code:** location, e.g. `firmware/common/`, added to both CMake projects (both are CubeMX/CMake now).
- **Daughterboard:** remove R23/R24 or snap the daughterboard off before connecting J3 to the F4 to link F4's UART output with G4's UART input (the ST-LINK's virtual COM port shares USART2), see [`../main/spec.md`](../main/spec.md).
- **Timeout value and command rate:** 50 ms / 1 kHz proposed.

Decided: the flywheel encoder goes to both controllers via a Y-cable (see [`../main/spec.md`](../main/spec.md)). The F4 reads the wheel speed directly, without the UART delay; the ESC's `velocity` in the status frame serves as a cross-check.

## To understand
- How does the current sense opamps measure the current - TIA?
- 6-MOSFET H-Bridge to PWM operation
- BEMF measurements from the H-Bridge to G4
