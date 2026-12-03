"""Live telemetry plots and controller commands.

    pendulum-telemetry-gui COM11
    pendulum-telemetry-gui COM11 --window-ms 50 --history 10

Plots: pendulum angle (from upright once zeroed, raw before), flywheel angle, flywheel
speed and the voltage setpoint u_q. The flywheel speed is drawn twice: the firmware's
estimate (20 ms window, the value the controller uses) and the host's over the
adjustable time window.

Controls: the gains K (filled in from the F4's log lines), Zero (pendulum hanging at
rest), Arm and Disarm. Only one program can open the port, so commands go through here.

If the serial port disappears (board unplugged, ST-LINK reset, flashing), the window
keeps running and reconnects once the port is back. Ctrl+C in the terminal closes it.
"""
import argparse
import math
import re
import signal
import sys
from collections import deque

import numpy as np
import pyqtgraph as pg
import serial
from pyqtgraph.Qt import QtCore, QtWidgets

from .protocol import (TYPE_ESC_STATUS, TYPE_LOG, EscStatus, FrameParser, SeqTracker, TelemetryV3, VelocityEstimator,
                       arm_frame, decode_telemetry, set_gains_frame, zero_frame)

POLL_MS = 20            # serial poll and redraw interval
RECONNECT_MS = 1000     # retry interval after the serial port was lost
FRAME_RATE = 100        # nominal telemetry rate, sizes the history buffers
MAX_GAP_US = 1_000_000  # larger timestamp jumps are a firmware restart, not elapsed time
GAINS_LOG = re.compile(r"gains k1 (\S+) k2 (\S+) k3 (\S+) k4 (\S+)")  # F4: "gains ..." / "default gains ..."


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
        self.fly_raw = VelocityEstimator(0)  # only for v2 frames, which have no firmware estimate
        self.fly_smooth = VelocityEstimator(self.window_s)

        n = int(history_s * FRAME_RATE * 1.2)
        self.t = deque(maxlen=n)              # seconds since the first frame, unwrapped
        self.pend_deg = deque(maxlen=n)
        self.fly_deg = deque(maxlen=n)
        self.fly_dps_fw = deque(maxlen=n)
        self.fly_dps_smooth = deque(maxlen=n)
        self.u_q = deque(maxlen=n)
        self._last_t_us = None
        self._t_s = 0.0
        self.frames = 0
        self.esc_summary = "ESC: no status yet"
        self.controller_summary = "controller: no v3 telemetry yet"
        self.zeroed = None

        # Controls, first row: speed window and status
        self.window_box = QtWidgets.QDoubleSpinBox()
        self.window_box.setRange(0, 1000)
        self.window_box.setDecimals(0)
        self.window_box.setSingleStep(5)
        self.window_box.setSuffix(" ms")
        self.window_box.setValue(window_ms)
        self.window_box.valueChanged.connect(self._window_changed)
        self.status = QtWidgets.QLabel()

        row1 = QtWidgets.QHBoxLayout()
        row1.addWidget(QtWidgets.QLabel("Flywheel speed window:"))
        row1.addWidget(self.window_box)
        row1.addStretch()
        row1.addWidget(self.status)

        # Second row: controller commands
        self.gain_edits = []
        row2 = QtWidgets.QHBoxLayout()
        for i in range(4):
            row2.addWidget(QtWidgets.QLabel(f"k{i + 1}"))
            edit = QtWidgets.QLineEdit()
            edit.setFixedWidth(90)
            edit.returnPressed.connect(self._send_gains)
            self.gain_edits.append(edit)
            row2.addWidget(edit)
        for text, slot in (("Send gains", self._send_gains), ("Zero (hanging)", self._zero),
                           ("Arm", lambda: self._send(arm_frame(True), "arm")),
                           ("Disarm", lambda: self._send(arm_frame(False), "disarm"))):
            button = QtWidgets.QPushButton(text)
            button.clicked.connect(slot)
            row2.addWidget(button)
        row2.addStretch()
        self.mode_label = QtWidgets.QLabel()
        row2.addWidget(self.mode_label)

        # Plots, sharing the time axis
        plots = pg.GraphicsLayoutWidget()
        self.p_pend = plots.addPlot(row=0, col=0, title="Pendulum angle")
        self.p_fly = plots.addPlot(row=1, col=0, title="Flywheel angle")
        self.p_vel = plots.addPlot(row=2, col=0, title="Flywheel speed")
        self.p_uq = plots.addPlot(row=3, col=0, title="Voltage setpoint u_q")
        for p, unit in ((self.p_pend, "deg"), (self.p_fly, "deg"), (self.p_vel, "deg/s"), (self.p_uq, "V")):
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setLabel("left", unit)
            p.getAxis("left").setWidth(70)  # equal axis widths keep the linked time axes aligned
            if p is not self.p_pend:
                p.setXLink(self.p_pend)
        self.p_uq.setLabel("bottom", "time", "s")
        self.p_vel.addLegend(offset=(10, 10))

        self.c_pend = self.p_pend.plot(pen=pg.mkPen("c", width=2))
        self.c_fly = self.p_fly.plot(pen=pg.mkPen("y", width=2))
        self.c_vel_fw = self.p_vel.plot(pen=pg.mkPen((150, 150, 150), width=1), name="firmware (20 ms)")
        self.c_vel_smooth = self.p_vel.plot(pen=pg.mkPen("m", width=2), name="host window")
        self.c_uq = self.p_uq.plot(pen=pg.mkPen("g", width=1))

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.addLayout(row1)
        layout.addLayout(row2)
        layout.addWidget(plots)
        self.setCentralWidget(central)
        self.resize(1100, 900)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(POLL_MS)

        self.reconnect_timer = QtCore.QTimer(self)
        self.reconnect_timer.timeout.connect(self._reconnect)

    # ------------------------------------------------------------ commands

    def _send(self, frame: bytes, what: str):
        try:
            self.ser.write(frame)
        except (serial.SerialException, OSError) as e:
            self.statusBar().showMessage(f"{what} not sent: {e}", 10000)

    def _send_gains(self):
        try:
            k = [float(e.text()) for e in self.gain_edits]
            frame = set_gains_frame(k)
        except ValueError:
            self.statusBar().showMessage("gains: four numbers needed", 10000)
            return
        self._send(frame, "gains")

    def _zero(self):
        answer = QtWidgets.QMessageBox.question(
            self, "Zero", "Is the pendulum hanging at rest?\nThis position becomes theta = 180 deg.")
        if answer == QtWidgets.QMessageBox.StandardButton.Yes:
            self._send(zero_frame(), "zero")

    # ------------------------------------------------------------ serial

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
            s = decode_telemetry(f)
            if s is not None:
                self._add_sample(s)
            elif f.type == TYPE_ESC_STATUS:
                self.esc_summary = EscStatus.decode(f.payload).summary()
            elif f.type == TYPE_LOG:
                text = f.payload.decode(errors="replace")
                self.statusBar().showMessage(text, 10000)
                m = GAINS_LOG.search(text)
                if m:
                    for edit, value in zip(self.gain_edits, m.groups()):
                        edit.setText(value)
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

    # ------------------------------------------------------------ data

    def _add_sample(self, s):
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
        smooth = self.fly_smooth.update(s.t_us, s.fly_counts, s.fly_ppr)

        if isinstance(s, TelemetryV3):
            zeroed = s.zeroed
            pend = math.degrees(s.theta) if zeroed else s.pend_deg
            fw = math.degrees(s.phi_dot)
            u_q = s.u_q
            self.controller_summary = (f"{s.mode_name}{'  saturated' if s.saturated else ''}"
                                       f"{'' if zeroed else '  not zeroed'}")
        else:
            zeroed, pend, u_q = False, s.pend_deg, np.nan
            raw = self.fly_raw.update(s.t_us, s.fly_counts, s.fly_ppr)
            fw = np.nan if raw is None else raw
        if zeroed != self.zeroed:
            self.zeroed = zeroed
            self.p_pend.setTitle("Pendulum angle from upright" if zeroed else "Pendulum angle (raw, not zeroed)")

        self.t.append(self._t_s)
        self.pend_deg.append(pend)
        self.fly_deg.append(s.fly_deg)
        self.fly_dps_fw.append(fw)
        self.fly_dps_smooth.append(np.nan if smooth is None else smooth)
        self.u_q.append(u_q)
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
        self.c_vel_fw.setData(t, np.asarray(self.fly_dps_fw)[keep], connect="finite")
        self.c_vel_smooth.setData(t, np.asarray(self.fly_dps_smooth)[keep], connect="finite")
        self.c_uq.setData(t, np.asarray(self.u_q)[keep], connect="finite")
        self.p_pend.setXRange(-self.history_s, 0, padding=0)
        self.mode_label.setText(self.controller_summary)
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
