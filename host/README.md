# pendulum-telemetry

Host-side tools for the inverted pendulum firmware: decoder for the binary frames the NUCLEO-F446RE sends over its ST-LINK virtual COM port (protocol: [`firmware/main/spec.md`, "Host protocol"](../firmware/main/spec.md#host-protocol)).

Managed with [uv](https://docs.astral.sh/uv/). Run all commands from this folder.

```
uv run pendulum-telemetry-gui COM11                 # live plots (pyqtgraph)
uv run pendulum-telemetry COM11                     # print decoded frames
uv run pendulum-telemetry COM11 --stats 5           # statistics after 5 s (rate, lost frames, CRC errors)
uv run pendulum-telemetry COM11 --csv out.csv --seconds 10
uv run pytest                                       # protocol tests, no hardware needed
```

The COM port number is the one Windows assigns to "STMicroelectronics STLink Virtual COM Port".

## Layout

- `src/pendulum_telemetry/protocol.py`: frame parser, CRC, payload types. Reusable for the GUI.
- `src/pendulum_telemetry/cli.py`: the `pendulum-telemetry` command.
- `src/pendulum_telemetry/gui.py`: the `pendulum-telemetry-gui` live view: pendulum angle, flywheel angle, and flywheel speed both frame by frame and over an adjustable window (`--window-ms`, also changeable in the window; 0 = frame by frame).
- `tests/`: pytest tests for the protocol.
- `scripts/esc_ke_step.py`: measures the back-EMF constant k_e on the ESC bench console (voltage steps, steady-state speeds, line fit). Run `uv run python scripts/esc_ke_step.py <ESC port>`; setup and results in [`measurements/README.md`](../measurements/README.md#gegen-emk-konstante-ke).
- `scripts/iw_pulse.py`: measures the wheel inertia I_w and k_t with voltage pulses on the hanging pendulum (angular momentum balance from the Nucleo's telemetry while the ESC bench console applies the pulses). Run `uv run python scripts/iw_pulse.py <Nucleo port> <ESC port>`, or `--analyze <csv>` to evaluate a recording again; see [`measurements/README.md`](../measurements/README.md#radträgheit-iw-und-drehmomentkonstante-kt).
- `scripts/esc_cogging.py`: measures the cogging dead band on the ESC bench console (slow voltage ramps until the wheel breaks away, rest positions give the cogging period). Run `uv run python scripts/esc_cogging.py <ESC port>`, or `--analyze <csv>`; see [`measurements/README.md`](../measurements/README.md#rastmoment).
