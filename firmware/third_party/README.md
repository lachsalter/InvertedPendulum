# Third-party code

Code from other projects, kept unchanged for reference. It is not part of the build.

| Folder | What | Source | License |
|---|---|---|---|
| [`DFRobot_BMX160/`](DFRobot_BMX160/) | DFRobot driver for the SEN0373 BMX160 module, version 1.0.1: Arduino library (`DFRobot_BMX160.h/.cpp`, I2C via `Wire`), Arduino examples in `examples/`, Raspberry Pi Python driver and examples in `python/raspberrypi/` | [github.com/DFRobot/DFRobot_BMX160](https://github.com/DFRobot/DFRobot_BMX160) (copy of the `master` branch) | MIT, see [`DFRobot_BMX160/LICENSE`](DFRobot_BMX160/LICENSE) |

The main firmware uses the STM32 HAL, not Arduino. The DFRobot library cannot be compiled into it as is. It serves as a reference for the register map, the init sequence (soft reset, power-up commands via `CMD` register 0x7E, magnetometer setup) and the scale factors.
