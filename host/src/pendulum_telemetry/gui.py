"""Live telemetry plots: pendulum angle, flywheel angle and flywheel speed.

    pendulum-telemetry-gui COM11
    pendulum-telemetry-gui COM11 --window-ms 50 --history 10

The flywheel speed is drawn twice: differenced frame by frame (thin) and over the
adjustable time window (thick), to show the quantisation of the frame-by-frame value.

If the serial port disappears (board unplugged, ST-LINK reset, flashing), the window
keeps running and reconnects once the port is back. Ctrl+C in the terminal closes it.
"""
import argparse
import signal
import sys
from collections import deque

import numpy as np
import pyqtgraph as pg
import serial
from pyqtgraph.Qt import QtCore, QtWidgets

from .protocol import (TYPE_ESC_STATUS, TYPE_LOG, TYPE_TELEMETRY_V2, EscStatus, FrameParser, SeqTracker,
                       TelemetryV2, VelocityEstimator)

POLL_MS = 20            # serial poll and redraw interval
RECONNECT_MS = 1000     # retry interval after the serial port was lost
FRAME_RATE = 200        # nominal telemetry rate, sizes the history buffers
MAX_GAP_US = 1_000_000  # larger timestamp jumps are a firmware restart, not elapsed time


class TelemetryWindow(QtWidgets.QMainWindow):
    def __init__(self, port: str, baud: int, window_ms: float, history_s: float):
        super().__init__()
        self.setWindowTitle(f"Pendulum telemetry - {port}")
        self.history_s = history_s
        self.port, self.baud = port, baud

        self.ser = serial.Serial(port, baud, timeout=0)
        self.ser.reset_input_buffer()
        self.parser = FrameParser()
        self.seq = SeqTracker()
        self.window_s = window_ms / 1000
        self.fly_raw = VelocityEstimator(0)
        self.fly_smooth = VelocityEstimator(self.window_s)

        n = int(history_s * FRAME_RATE * 1.2)
        self.t = deque(maxlen=n)              # seconds since the first frame, unwrapped
        self.pend_deg = deque(maxlen=n)
        self.fly_deg = deque(maxlen=n)
        self.fly_dps_raw = deque(maxlen=n)
        self.fly_dps_smooth = deque(maxlen=n)
        self._last_t_us = None
        self._t_s = 0.0
        self.frames = 0
        self.esc_summary = "ESC: no status yet"

        # Controls
        self.window_box = QtWidgets.QDoubleSpinBox()
        self.window_box.setRange(0, 1000)
        self.window_box.setDecimals(0)
        self.window_box.setSingleStep(5)
        self.window_box.setSuffix(" ms")
        self.window_box.setValue(window_ms)
        self.window_box.valueChanged.connect(self._window_changed)
        self.status = QtWidgets.QLabel()

        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel("Flywheel speed window:"))
        controls.addWidget(self.window_box)
        controls.addStretch()
        controls.addWidget(self.status)

        # Plots, sharing the time axis
        plots = pg.GraphicsLayoutWidget()
        self.p_pend = plots.addPlot(row=0, col=0, title="Pendulum angle")
        self.p_fly = plots.addPlot(row=1, col=0, title="Flywheel angle")
        self.p_vel = plots.addPlot(row=2, col=0, title="Flywheel speed")
        for p, unit in ((self.p_pend, "deg"), (self.p_fly, "deg"), (self.p_vel, "deg/s")):
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setLabel("left", unit)
            p.getAxis("left").setWidth(70)  # equal axis widths keep the linked time axes aligned
        self.p_vel.setLabel("bottom", "time", "s")
        self.p_fly.setXLink(self.p_pend)
        self.p_vel.setXLink(self.p_pend)
        self.p_vel.addLegend(offset=(10, 10))

        self.c_pend = self.p_pend.plot(pen=pg.mkPen("c", width=2))
        self.c_fly = self.p_fly.plot(pen=pg.mkPen("y", width=2))
        self.c_vel_raw = self.p_vel.plot(pen=pg.mkPen((150, 150, 150), width=1), name="frame by frame (5 ms)")
        self.c_vel_smooth = self.p_vel.plot(pen=pg.mkPen("m", width=2), name="windowed")

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.addLayout(controls)
        layout.addWidget(plots)
        self.setCentralWidget(central)
        self.resize(1000, 750)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(POLL_MS)

        self.reconnect_timer = QtCore.QTimer(self)
        self.reconnect_timer.timeout.connect(self._reconnect)

    def _window_changed(self, value_ms: float):
        self.window_s = value_ms / 1000
        self.fly_smooth = VelocityEstimator(self.window_s)

    def _poll(self):
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
        except (serial.SerialException, OSError) as e:
            self._connection_lost(e)
            return
        for f in self.parser.feed(data):
            self.seq.update(f.seq)
            if f.type == TYPE_TELEMETRY_V2:
                self._add_sample(TelemetryV2.decode(f.payload))
            elif f.type == TYPE_ESC_STATUS:
                self.esc_summary = EscStatus.decode(f.payload).summary()
            elif f.type == TYPE_LOG:
                self.statusBar().showMessage(f.payload.decode(errors="replace"), 10000)
        self._redraw()

    def _connection_lost(self, error: Exception):
        # Stop polling instead of raising on every tick; retry opening the port periodically
        self.timer.stop()
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass
        self.statusBar().showMessage(f"{self.port}: connection lost ({error}), reconnecting ...")
        self.reconnect_timer.start(RECONNECT_MS)

    def _reconnect(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
        except (serial.SerialException, OSError):
            return  # port not back yet, try again on the next tick
        self.reconnect_timer.stop()
        self.parser = FrameParser()
        self.seq = SeqTracker()
        self._last_t_us = None  # continue the time axis instead of jumping by the outage
        self.statusBar().showMessage(f"{self.port}: reconnected", 5000)
        self.timer.start(POLL_MS)

    def _add_sample(self, s: TelemetryV2):
        if self._last_t_us is not None:
            dt_us = (s.t_us - self._last_t_us) & 0xFFFFFFFF  # unwrap the 32-bit timestamp
            if dt_us > MAX_GAP_US:
                # Firmware restart (timestamps start over) or a reconnect: treat as a
                # discontinuity, advance by one frame and restart the speed estimates
                dt_us = 1_000_000 // FRAME_RATE
                self.fly_raw = VelocityEstimator(0)
                self.fly_smooth = VelocityEstimator(self.window_s)
            self._t_s += dt_us * 1e-6
        self._last_t_us = s.t_us
        raw = self.fly_raw.update(s.t_us, s.fly_counts, s.fly_ppr)
        smooth = self.fly_smooth.update(s.t_us, s.fly_counts, s.fly_ppr)

        self.t.append(self._t_s)
        self.pend_deg.append(s.pend_deg)
        self.fly_deg.append(s.fly_deg)
        self.fly_dps_raw.append(np.nan if raw is None else raw)
        self.fly_dps_smooth.append(np.nan if smooth is None else smooth)
        self.frames += 1

    def _redraw(self):
        if not self.t:
            return
        t = np.asarray(self.t)
        t = t - t[-1]  # newest sample at 0, history to the left
        keep = t >= -self.history_s
        t = t[keep]
        self.c_pend.setData(t, np.asarray(self.pend_deg)[keep])
        self.c_fly.setData(t, np.asarray(self.fly_deg)[keep])
        self.c_vel_raw.setData(t, np.asarray(self.fly_dps_raw)[keep], connect="finite")
        self.c_vel_smooth.setData(t, np.asarray(self.fly_dps_smooth)[keep], connect="finite")
        self.p_pend.setXRange(-self.history_s, 0, padding=0)
        self.status.setText(f"{self.esc_summary}      frames {self.frames}   lost {self.seq.lost}   "
                            f"crc errors {self.parser.crc_errors}")

    def closeEvent(self, event):
        self.timer.stop()
        self.reconnect_timer.stop()
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass
        super().closeEvent(event)


def main():
    ap = argparse.ArgumentParser(prog="pendulum-telemetry-gui", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="serial port, e.g. COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--window-ms", type=float, default=50, help="flywheel speed window (default 50 ms)")
    ap.add_argument("--history", type=float, default=10, metavar="SECONDS", help="visible time span (default 10 s)")
    args = ap.parse_args()

    app = pg.mkQApp("Pendulum telemetry")
    win = TelemetryWindow(args.port, args.baud, args.window_ms, args.history)
    # Python only sees Ctrl+C while it runs bytecode; the poll timer runs Python code
    # every 20 ms, so the handler gets a chance to close the window
    signal.signal(signal.SIGINT, lambda *_: win.close())
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
