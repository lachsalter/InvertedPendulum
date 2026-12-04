"""Live telemetry plots and controller commands.

    pendulum-telemetry-gui COM11
    pendulum-telemetry-gui COM11 --window-ms 50 --history 10

Four plots on a shared time axis; a dropdown above each one selects what it shows.
By default: the pendulum angle from the encoder against the one the F4 estimates from
the IMU (ImuTheta, imu_theta.md), their difference, the speeds from encoder and gyro,
and the voltage setpoint. Further: pendulum angle (from upright once zeroed, raw
before) and speed, the IMU's accelerometer angle and gyro bias estimate, flywheel angle and
speed, torque and voltage setpoint of the controller, and the BMX160 IMU in SI units:
specific force f [m/s^2] and angular rate omega [rad/s] per axis or as x/y/z groups,
|f| and the sensor temperature. The flywheel speed is drawn twice: the firmware's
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
from dataclasses import dataclass

import numpy as np
import pyqtgraph as pg
import serial
from pyqtgraph.Qt import QtCore, QtWidgets

from .protocol import (HOST_BAUD, TYPE_ESC_STATUS, TYPE_IMU, TYPE_IMU_ANGLE, TYPE_LOG, EscStatus, FrameParser, Imu,
                       ImuAngle, SeqTracker, TelemetryV3, TimeUnwrapper, VelocityEstimator, arm_frame, decode_telemetry,
                       set_gains_frame, zero_frame)

POLL_MS = 20            # serial poll and redraw interval
RECONNECT_MS = 1000     # retry interval after the serial port was lost
FRAME_RATE = 100        # nominal rate of telemetry and IMU frames, sizes the history buffers
MAX_GAP_US = 1_000_000  # larger timestamp jumps are a firmware restart, not elapsed time
GAINS_LOG = re.compile(r"gains k1 (\S+) k2 (\S+) k3 (\S+) k4 (\S+)")  # F4: "gains ..." / "default gains ..."

# Time series, filled from the frames: key -> unit (the plot's axis label)
SERIES = {
    "pend": "deg", "pend_rate": "deg/s", "fly": "deg", "fly_rate_fw": "deg/s", "fly_rate_host": "deg/s",
    "tau": "N m", "u_q": "V",
    "acc_x": "m/s²", "acc_y": "m/s²", "acc_z": "m/s²", "acc_norm": "m/s²",
    "gyr_x": "rad/s", "gyr_y": "rad/s", "gyr_z": "rad/s",
    "imu_temp": "°C",
    "imu_theta": "deg", "imu_theta_acc": "deg", "imu_rate": "deg/s", "imu_bias": "deg/s",
    "theta_err": "deg",  # derived at redraw: IMU angle minus the encoder angle at the IMU's stamps
}

XYZ = ((230, 80, 80), (80, 200, 80), (90, 140, 255))  # x red, y green, z blue
IMU_COLOUR = (255, 160, 60)


@dataclass(frozen=True)
class View:
    """One dropdown entry: a title and the series it draws, as (key, colour, legend name)."""
    title: str
    curves: tuple


VIEWS = [
    View("θ: encoder vs IMU", (("pend", "w", "encoder"), ("imu_theta", IMU_COLOUR, "IMU (F4, fused)"))),
    View("θ: IMU − encoder", (("theta_err", IMU_COLOUR, None),)),
    View("θ̇: encoder vs IMU gyro", (("pend_rate", "w", "encoder (20 ms)"), ("imu_rate", IMU_COLOUR, "IMU gyro"))),
    View("θ: encoder vs IMU fused vs accelerometer", (("pend", "w", "encoder"), ("imu_theta_acc", (150, 150, 150), "IMU accelerometer (compensated)"),
                                                     ("imu_theta", IMU_COLOUR, "IMU fused"))),
    View("IMU gyro bias estimate", (("imu_bias", IMU_COLOUR, None),)),
    View("Pendulum angle", (("pend", "c", None),)),
    View("Pendulum speed θ̇", (("pend_rate", "c", None),)),
    View("Flywheel angle", (("fly", "y", None),)),
    View("Flywheel speed", (("fly_rate_fw", (150, 150, 150), "firmware (20 ms)"), ("fly_rate_host", "m", "host window"))),
    View("Torque command τ", (("tau", "w", None),)),
    View("Voltage setpoint u_q", (("u_q", "g", None),)),
    View("IMU specific force f x/y/z", tuple((f"acc_{a}", c, f"f_{a}") for a, c in zip("xyz", XYZ))),
    View("IMU f_x", (("acc_x", XYZ[0], None),)),
    View("IMU f_y", (("acc_y", XYZ[1], None),)),
    View("IMU f_z", (("acc_z", XYZ[2], None),)),
    View("IMU |f|", (("acc_norm", "w", None),)),
    View("IMU angular rate ω x/y/z", tuple((f"gyr_{a}", c, f"ω_{a}") for a, c in zip("xyz", XYZ))),
    View("IMU ω_x", (("gyr_x", XYZ[0], None),)),
    View("IMU ω_y", (("gyr_y", XYZ[1], None),)),
    View("IMU ω_z", (("gyr_z", XYZ[2], None),)),
    View("IMU temperature", (("imu_temp", (255, 160, 60), None),)),
]
DEFAULT_VIEWS = ("θ: encoder vs IMU", "θ: IMU − encoder", "θ̇: encoder vs IMU gyro", "Voltage setpoint u_q")
N_PLOTS = len(DEFAULT_VIEWS)


class Series:
    """Samples of one quantity with their own time stamps (frame types arrive at their own times)."""

    def __init__(self, maxlen: int):
        self.t = deque(maxlen=maxlen)
        self.v = deque(maxlen=maxlen)

    def append(self, t: float, v: float):
        self.t.append(t)
        self.v.append(v)


class PlotPanel:
    """A dropdown and the plot below it, redrawn with the selected view."""

    def __init__(self, view: View, on_change):
        self.combo = QtWidgets.QComboBox()
        self.combo.addItems([v.title for v in VIEWS])
        self.combo.setCurrentText(view.title)
        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.getAxis("left").setWidth(70)  # equal axis widths keep the linked time axes aligned
        for side in ("left", "bottom"):
            self.plot.getAxis(side).enableAutoSIPrefix(False)  # values in the series' own unit, no m/k scaling
        self.legend = self.plot.addLegend(offset=(10, 10))
        self.view = None
        self.curves = []  # (series key, PlotDataItem)
        self.set_view(view)
        self.combo.currentIndexChanged.connect(lambda i: (self.set_view(VIEWS[i]), on_change()))

    def set_view(self, view: View):
        self.view = view
        for _, item in self.curves:
            self.plot.removeItem(item)
        self.legend.clear()
        self.curves = [(key, self.plot.plot(pen=pg.mkPen(colour, width=2 if len(view.curves) == 1 else 1.5),
                                             name=name))
                       for key, colour, name in view.curves]
        self.legend.setVisible(any(name for _, _, name in view.curves))
        self.plot.setTitle(view.title)
        self.plot.setLabel("left", SERIES[view.curves[0][0]])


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
        self.clock = TimeUnwrapper(MAX_GAP_US, 1 / FRAME_RATE)
        self.window_s = window_ms / 1000
        self.fly_raw = VelocityEstimator(0)  # only for v2 frames, which have no firmware estimate
        self.fly_smooth = VelocityEstimator(self.window_s)

        n = int(history_s * FRAME_RATE * 1.2)
        self.series = {key: Series(n) for key in SERIES}
        self.frames = 0
        self.imu_frames = 0
        self.esc_summary = "ESC: no status yet"
        self.imu_summary = "IMU: no data yet"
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

        # Plots, each with its dropdown, sharing the time axis
        views = {v.title: v for v in VIEWS}
        plots = QtWidgets.QVBoxLayout()
        plots.setSpacing(2)
        self.panels = []
        for title in DEFAULT_VIEWS:
            panel = PlotPanel(views[title], self._redraw)
            if self.panels:
                panel.plot.setXLink(self.panels[0].plot)
            plots.addWidget(panel.combo)
            plots.addWidget(panel.plot, stretch=1)
            self.panels.append(panel)
        self.panels[-1].plot.setLabel("bottom", "time", "s")

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.addLayout(row1)
        layout.addLayout(row2)
        layout.addLayout(plots, stretch=1)
        self.setCentralWidget(central)
        self.resize(1100, 950)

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
            elif f.type == TYPE_IMU:
                self._add_imu(Imu.decode(f.payload))
            elif f.type == TYPE_IMU_ANGLE:
                self._add_imu_angle(ImuAngle.decode(f.payload))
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
        self.clock.reset()  # continue the time axis instead of jumping by the outage
        self.statusBar().showMessage(f"{self.port}: reconnected", 5000)
        self.timer.start(POLL_MS)

    # ------------------------------------------------------------ data

    def _time(self, t_us: int) -> float:
        t, restarted = self.clock.update(t_us)
        if restarted:
            # Firmware restart (timestamps start over): restart the speed estimates
            self.fly_raw = VelocityEstimator(0)
            self.fly_smooth = VelocityEstimator(self.window_s)
        return t

    def _add_sample(self, s):
        t = self._time(s.t_us)
        smooth = self.fly_smooth.update(s.t_us, s.fly_counts, s.fly_ppr)

        if isinstance(s, TelemetryV3):
            zeroed = s.zeroed
            pend = math.degrees(s.theta) if zeroed else s.pend_deg
            pend_rate = math.degrees(s.theta_dot)
            fw = math.degrees(s.phi_dot)
            tau, u_q = s.tau, s.u_q
            self.controller_summary = (f"{s.mode_name}{'  saturated' if s.saturated else ''}"
                                       f"{'' if zeroed else '  not zeroed'}")
        else:
            zeroed, pend, pend_rate, tau, u_q = False, s.pend_deg, np.nan, np.nan, np.nan
            raw = self.fly_raw.update(s.t_us, s.fly_counts, s.fly_ppr)
            fw = np.nan if raw is None else raw
        self.zeroed = zeroed

        for key, value in (("pend", pend), ("pend_rate", pend_rate), ("fly", s.fly_deg), ("fly_rate_fw", fw),
                           ("fly_rate_host", np.nan if smooth is None else smooth), ("tau", tau), ("u_q", u_q)):
            self.series[key].append(t, value)
        self.frames += 1

    def _add_imu(self, m: Imu):
        t = self._time(m.t_us)
        f = m.acc_ms2
        w = m.gyr_rad_s
        temp = m.temperature_c
        for axis, fa, wa in zip("xyz", f, w):
            self.series[f"acc_{axis}"].append(t, fa)
            self.series[f"gyr_{axis}"].append(t, wa)
        self.series["acc_norm"].append(t, math.sqrt(f[0] ** 2 + f[1] ** 2 + f[2] ** 2))
        self.series["imu_temp"].append(t, np.nan if temp is None else temp)
        self.imu_frames += 1
        self.imu_summary = (f"IMU ±{m.acc_fs_g} g ±{m.gyr_fs_dps} °/s  "
                            f"{'-' if temp is None else f'{temp:.1f} °C'}  read errors {m.read_errors}")

    def _add_imu_angle(self, a: ImuAngle):
        t = self._time(a.t_us)
        for key, value in (("imu_theta", a.theta), ("imu_theta_acc", a.theta_acc), ("imu_rate", a.theta_dot),
                           ("imu_bias", a.bias)):
            self.series[key].append(t, math.degrees(value))

    def _theta_error(self):
        """IMU angle minus the encoder angle, interpolated at the IMU's stamps (NaN until zeroed)."""
        imu, enc = self.series["imu_theta"], self.series["pend"]
        t = np.asarray(imu.t)
        if len(enc.t) < 2 or not self.zeroed:
            return t, np.full(len(t), np.nan)
        te = np.asarray(enc.t)
        ve = np.degrees(np.unwrap(np.radians(np.asarray(enc.v))))  # no jumps at +-180 deg for the interpolation
        err = np.asarray(imu.v) - np.interp(t, te, ve, left=np.nan, right=np.nan)
        return t, (err + 180.0) % 360.0 - 180.0

    def _redraw(self):
        t_now = self.clock.t_s
        for panel in self.panels:
            for key, item in panel.curves:
                if key == "theta_err":
                    t, v = self._theta_error()
                else:
                    t, v = np.asarray(self.series[key].t), np.asarray(self.series[key].v)
                if not len(t):
                    item.setData([], [])
                    continue
                t = t - t_now  # newest sample at 0, history to the left
                keep = t >= -self.history_s
                item.setData(t[keep], v[keep], connect="finite")
            if panel.view.title == "Pendulum angle" and self.zeroed is not None:
                panel.plot.setTitle("Pendulum angle from upright" if self.zeroed
                                    else "Pendulum angle (raw, not zeroed)")
        self.panels[0].plot.setXRange(-self.history_s, 0, padding=0)
        self.mode_label.setText(self.controller_summary)
        self.status.setText(f"{self.esc_summary}      {self.imu_summary}      frames {self.frames + self.imu_frames}"
                            f"   lost {self.seq.lost}   crc errors {self.parser.crc_errors}")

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
    ap.add_argument("--baud", type=int, default=HOST_BAUD)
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
