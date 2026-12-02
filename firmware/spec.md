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
    NUC <-->|"USART1<br>PA9 TX → J3-3 RX<br>PA10 RX ← J3-2 TX"| ESC
    NUC <-->|"5 V, GND<br>A/B/X → PB6/PB7/PB8<br>TIM4 CH1/CH2/CH3"| ENCF
    PSU ==>|"12 V, GND"| ESC
    ESC ==>|"phases U/V/W"| MOT
    ENCF ---|"shaft"| MOT
    ENCF -.->|"A/B/Z → J8, parallel (open)"| ESC
```

Thick lines carry motor power, thin lines signals (the encoders also get 5 V and GND from the Nucleo), dashed lines are still open. All GNDs are tied to a common ground. Pin details are in [Pinout](#pinout).

## Pinout

### Flywheel encoder (AMT103)

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Power | 5V | 5V |
| Power | G | Common GND |
| Output | A | TIM4_CH1, PB6 (AF2) |
| Output | B | TIM4_CH2, PB7 (AF2) |
| Output | X | TIM4_CH3, PB8 (AF2) |

### Pendulum encoder (AMT103)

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
| Input | UART2_RX (J3 pin 3, G431 PB4) | USART1_TX, PA9 (AF7) |
| Input | PWM (J3 pin 4, G431 PA15) | - |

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

Binary frames from the F4 to the host PC over USART2 (Nucleo ST-LINK virtual COM port), 115200 Bd 8N1. All multi-byte values are little-endian.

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

**Receiver:** search for the sync word, read type/len/seq, wait for the payload and CRC, verify the CRC. On a mismatch, discard the frame and resume the search at the byte after the sync word. Unknown types are skipped using len. For types with a fixed payload length (telemetry v2: 25), a header with a different len is a false sync and is rejected right away, without waiting for len bytes.

### Frame types

| Type | Name | Rate | Payload |
| --- | --- | --- | --- |
| 0x01 | (retired) | - | Telemetry v1, replaced by v2 |
| 0x02 | Log | on event | ASCII text, no terminator |
| 0x03 | Telemetry v2 | 200 Hz | Encoder raw values and resolutions, see below (25 bytes) |

### Telemetry v2 (type 0x03)

| Offset | Type | Field | Description |
| --- | --- | --- | --- |
| 0 | uint32 | t_us | TIM5 timestamp of the sample in µs, wraps after ~71.6 min |
| 4 | int32 | pend_counts | Pendulum encoder position in counts (x4), since power-up |
| 8 | int32 | fly_counts | Flywheel encoder position in counts (x4), since power-up |
| 12 | int32 | pend_idx_counts | Pendulum position at the last index pulse |
| 16 | int32 | fly_idx_counts | Flywheel position at the last index pulse |
| 20 | uint8 | flags | bit 0: pendulum index seen, bit 1: flywheel index seen |
| 21 | uint16 | pend_ppr | Pendulum encoder resolution in pulses per revolution |
| 23 | uint16 | fly_ppr | Flywheel encoder resolution in pulses per revolution |

33 bytes per frame; at 200 Hz that is 6.6 kB/s, a bit more than half of what 115200 Bd can carry. The index counts are only valid once the corresponding flag is set.

The firmware only sends raw counts; conversion to degrees and speeds happens on the host, with the PPR from the same frame: angle = counts x 360° / (4 x PPR) (x4 decoding). The PPR values are set by each AMT103's DIP switches and exist only once, as constants in the firmware (`PENDULUM_PPR`, `FLYWHEEL_PPR` in `app.cpp`). They configure the encoders and are sent in every frame, so firmware and host cannot drift apart, and a host that connects mid-stream has them with the first frame. Keep the constants in sync with the DIP switches.

| Encoder | PPR | Counts per revolution | Resolution |
| --- | --- | --- | --- |
| Pendulum | 2048 | 8192 | 0.044° |
| Flywheel | 200 | 800 | 0.45° |

## Notes

- **5 V encoder signals:** the AMT103 runs on 5 V and its outputs reach about 4.2 V. All encoder pins (PA6, PA7, PB0, PB6, PB7, PB8) are 5 V tolerant (FT) per the F446 datasheet pin table, as long as they are not in analog mode.
- **TIM4 instead of TIM5 for the flywheel:** in this package TIM5 only exists on PA0-PA3, which collides with the heartbeat LED (PA0) and the Nucleo's virtual COM port (PA2/PA3). TIM4 is only available on PB6-PB9. TIM5 is still used, but only internally as the timestamp counter, without pins.
- **Open: BMX160 IMU interface.** The BMX160 supports I2C and SPI. I2C1 is out (PB6/PB7 taken by TIM4, PB8 by the flywheel index). Free options per the F446 datasheet, all pins FT:
  - I2C2: SCL PB10, SDA PC12 (AF4). PB11 is not bonded out in LQFP64.
  - I2C3: SCL PA8, SDA PC9 (AF4).
  - SPI2: SCK PB13, MISO PB14, MOSI PB15 (AF5), CS on any GPIO, e.g. PB12.
  - SPI3: SCK PC10, MISO PC11, MOSI PC12 (AF6), CS on any GPIO.
- **TIM3 and TIM4 are 16 bit:** the `Encoder` class extends the hardware counter to a 32-bit position in software by adding the signed 16-bit difference at every `update()`. This works for any PPR, as long as fewer than 32768 counts pass between two updates: at the 5 ms telemetry period that is 800 rev/s for the pendulum (8192 counts/rev) and 8000 rev/s for the flywheel (800 counts/rev), far above anything mechanical.
- **ESC UART:** keep the ESC daughterboard's R23/R24 removed (or the daughterboard snapped off) so the ST-LINK's virtual COM port does not share USART2 with the F4. USART2 on the F4 (PA2/PA3) stays free for the Nucleo's own virtual COM port.
- **Open:** the ESC's FOC needs the flywheel encoder on its own J8 connector (A/B/Z on G431 PB6/PB7/PB8). If the F4 also reads it, both connect in parallel to the same AMT103 outputs.
