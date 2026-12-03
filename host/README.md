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
- `scripts/esc_ke_step.py`: measures the back-EMF constant k_e on the ESC bench console (voltage steps, steady-state speeds, line fit). Run `uv run python scripts/esc_ke_step.py <ESC port>`; setup and results in [`control.md`](../control.md#messwerte).
