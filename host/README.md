# pendulum-telemetry

Host-side tools for the inverted pendulum firmware: decoder for the binary frames the NUCLEO-F446RE sends over its ST-LINK virtual COM port, and the commands for its balance controller (protocol: [`firmware/main/spec.md`, "Host protocol"](../firmware/main/spec.md#host-protocol)).

Managed with [uv](https://docs.astral.sh/uv/). Run all commands from this folder.

```
uv run pendulum-telemetry-gui COM11                 # live plots and controller buttons (pyqtgraph)
uv run pendulum-telemetry COM11                     # print decoded frames
uv run pendulum-telemetry COM11 --stats 5           # statistics after 5 s (rate, lost frames, CRC errors)
uv run pendulum-telemetry COM11 --csv out.csv --seconds 10
uv run pendulum-telemetry COM11 --csv tel.csv --imu-csv imu.csv --seconds 60   # telemetry and IMU frames
uv run pendulum-telemetry COM11 --zero              # pendulum hangs at rest: set the angle zero
uv run pendulum-telemetry COM11 --gains -5.8832 -0.30644 -0.0018831 -0.0072725 --arm
uv run pendulum-telemetry COM11 --disarm
uv run pytest                                       # protocol tests, no hardware needed
```

Baud rate: 230400 (the default of all commands, `HOST_BAUD` in `protocol.py`; firmware/main/spec.md "Host protocol"). The COM port number is the one Windows assigns to "STMicroelectronics STLink Virtual COM Port". Only one program can open it: while the GUI runs, send commands with its buttons.

**Balancing:** pendulum hanging at rest → Zero → Arm (the ESC aligns, the wheel turns briefly) → lift the pendulum towards upright; the controller engages within 8° (let go before that: a hand holding it after engagement uses up the wheel's speed range) and lets go beyond 25° or after 0.5 s of saturation. The gains come from `pendulum-lqr` in [`simulation/`](../simulation/README.md), which prints the `--gains` line; the GUI fills its gain fields from the F4's log lines. Details: [`firmware/main/spec.md`, "Balance controller"](../firmware/main/spec.md#balance-controller).

## Layout

- `src/pendulum_telemetry/protocol.py`: frame parser, CRC, payload types (telemetry v3, and v2 for old recordings; IMU with conversion to SI units), command frames. Reusable for the GUI.
- `src/pendulum_telemetry/cli.py`: the `pendulum-telemetry` command.
- `src/pendulum_telemetry/gui.py`: the `pendulum-telemetry-gui` live view: four plots on a shared time axis, each with a dropdown for what it shows: pendulum angle (from upright once zeroed) and speed, flywheel angle and speed (the firmware's 20 ms estimate and the host's over an adjustable window, `--window-ms`), torque τ, voltage setpoint u_q, and the BMX160 IMU in SI units (specific force f in m/s² and angular rate ω in rad/s, per axis or x/y/z together, |f|, temperature). Gain fields and Zero / Arm / Disarm buttons.
- `tests/`: pytest tests for the protocol.
- `scripts/esc_ke_step.py`: measures the back-EMF constant k_e on the ESC bench console (voltage steps, steady-state speeds, line fit). Run `uv run python scripts/esc_ke_step.py <ESC port>`; setup and results in [`measurements/README.md`](../measurements/README.md#gegen-emk-konstante-ke).
- `scripts/iw_pulse.py`: measures the wheel inertia I_w and k_t with voltage pulses on the hanging pendulum (angular momentum balance from the Nucleo's telemetry while the ESC bench console applies the pulses). Run `uv run python scripts/iw_pulse.py <Nucleo port> <ESC port>`, or `--analyze <csv>` to evaluate a recording again; see [`measurements/README.md`](../measurements/README.md#radträgheit-iw-und-drehmomentkonstante-kt).
- `scripts/imu_theta.py`: pendulum angle θ from the BMX160 at the tip, against the encoder as reference. Fits the calibration (pivot axis in sensor coordinates, gyro bias, IMU lag, mounting angle, lever arm, accelerometer offsets) on a recording with `--csv` and `--imu-csv`, then runs a causal IMU-only estimator (gyro-only, raw and motion-compensated accelerometer angle, complementary filter with bias estimate) and prints the errors per segment (all, near upright, at rest, moving). Record about 60 s: hanging at rest ~10 s, one slow full turn by hand, free swings from ~90° and from near upright. `uv run python scripts/imu_theta.py tel.csv imu.csv --save calib.json --plot`; evaluate other recordings (e.g. balancing) with `--calib calib.json`. Tested on a simulated recording (`tests/test_imu_theta.py`). Method and results: [`imu_theta.md`](../imu_theta.md).
- `scripts/esc_cogging.py`: measures the cogging dead band on the ESC bench console (slow voltage ramps until the wheel breaks away, rest positions give the cogging period). Run `uv run python scripts/esc_cogging.py <ESC port>`, or `--analyze <csv>`; see [`measurements/README.md`](../measurements/README.md#rastmoment).
