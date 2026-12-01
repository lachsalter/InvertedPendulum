# Peripherals

Pin map for the NUCLEO-F446RE (STM32F446RE, LQFP64).

## Flywheel encoder (AMT103)

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Power | 5V | 5V |
| Power | G | Common GND |
| Output | A | TIM4_CH1, PB6 (AF2) |
| Output | B | TIM4_CH2, PB7 (AF2) |
| Output | X | TIM4_CH3, PB8 (AF2) |

## Pendulum encoder (AMT103)

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Power | 5V | 5V |
| Power | G | Common GND |
| Output | A | TIM3_CH1, PA6 (AF2) |
| Output | B | TIM3_CH2, PA7 (AF2) |
| Output | X | TIM3_CH3, PB0 (AF2) |

## Flywheel motor controller (B-G431B-ESC1)

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Power | 12V | 12V |
| Power | GND | Common GND |
| Output | UART2_TX (J3 pin 2, G431 PB3) | USART1_RX, PA10 (AF7) |
| Input | UART2_RX (J3 pin 3, G431 PB4) | USART1_TX, PA9 (AF7) |
| Input | PWM (J3 pin 4, G431 PA15) | - |

## Heartbeat LED

| Type | Pins naming | Connected to |
| --- | --- | --- |
| Output | - | TIM2_CH1, PA0 (AF1) |

## Timers

| Timer | Width | Use | Mode |
| --- | --- | --- | --- |
| TIM2 | 32 bit | Heartbeat LED | CH1 output compare toggle, CC1 interrupt advances CCR1 |
| TIM3 | 16 bit | Pendulum encoder | Encoder mode 3 (x4) on CH1/CH2, CH3 input capture of the index |
| TIM4 | 16 bit | Flywheel encoder | Encoder mode 3 (x4) on CH1/CH2, CH3 input capture of the index |

## Notes

- **5 V encoder signals:** the AMT103 runs on 5 V and its outputs reach about 4.2 V. All encoder pins (PA6, PA7, PB0, PB6, PB7, PB8) are 5 V tolerant (FT) per the F446 datasheet pin table, as long as they are not in analog mode.
- **TIM4 instead of TIM5 for the flywheel:** in this package TIM5 only exists on PA0-PA3, which collides with the heartbeat LED (PA0) and the Nucleo's virtual COM port (PA2/PA3). TIM4 is only available on PB6-PB9.
- **Open: BMX160 IMU interface.** The BMX160 supports I2C and SPI. I2C1 is out (PB6/PB7 taken by TIM4, PB8 by the flywheel index). Free options per the F446 datasheet, all pins FT:
  - I2C2: SCL PB10, SDA PC12 (AF4). PB11 is not bonded out in LQFP64.
  - I2C3: SCL PA8, SDA PC9 (AF4).
  - SPI2: SCK PB13, MISO PB14, MOSI PB15 (AF5), CS on any GPIO, e.g. PB12.
  - SPI3: SCK PC10, MISO PC11, MOSI PC12 (AF6), CS on any GPIO.
- **TIM3 and TIM4 are 16 bit:** at 2048 PPR there are 8192 counts per revolution, so the counters wrap after exactly 8 revolutions. The angle modulo one revolution is unaffected, and speed from count differences works with an `int16_t` cast as long as fewer than 32768 counts pass between two reads (at a 1 ms loop: up to 4000 rev/s). Requires a power-of-two PPR (2048, 1024, 512, 256).
- **ESC UART:** keep the ESC daughterboard's R23/R24 removed (or the daughterboard snapped off) so the ST-LINK's virtual COM port does not share USART2 with the F4. USART2 on the F4 (PA2/PA3) stays free for the Nucleo's own virtual COM port.
- **Open:** the ESC's FOC needs the flywheel encoder on its own J8 connector (A/B/Z on G431 PB6/PB7/PB8). If the F4 also reads it, both connect in parallel to the same AMT103 outputs.
