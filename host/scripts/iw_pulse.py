#!/usr/bin/env python3
"""Measure the wheel inertia I_w (and from it k_t) with voltage pulses on the hanging pendulum.

The motor torque, cogging and wheel bearing friction act between wheel and pendulum
and cannot change the total angular momentum; only gravity does (plus a little
friction in the pendulum bearing). With J = I_p + I_w (measured with the wheel held
by cogging, see control.md) and both starting at rest:

    J * dtheta(t) + I_w * dphi(t) = -mgl * double integral of sin(theta)

theta: pendulum angle from the hanging rest position, phi: wheel angle relative to
the pendulum (both from the Nucleo's telemetry). Only angles, no derivatives: I_w
follows from a least-squares fit over the first part of each pulse. Its sign tells
whether the two encoders count in the same direction.

k_t then follows from the mechanical time constant of the clamped-pendulum voltage
steps (tau_m = I_w R / (k_t k_e)) and, as a cross-check, directly from the wheel's
absolute angular momentum at the end of each pulse:
    I_w * omega_abs = k_t / R * integral (u_q - u_0 - k_e * |phi_dot|) dt

Setup: pendulum hanging and free (not clamped), Nucleo on (telemetry, encoder power),
ESC bench build aligned or alignable, 12 V, wheel free. Close the telemetry GUI and
any terminal on the two ports.

Run from host/:
    uv run python scripts/iw_pulse.py /dev/cu.usbmodem11403 /dev/cu.usbmodem11103
    uv run python scripts/iw_pulse.py NUCLEO ESC --volts 2 --ms 300 --repeats 3
    uv run python scripts/iw_pulse.py --analyze ../measurements/<file>.csv    # evaluate again
"""
import argparse
import csv
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import serial

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from esc_ke_step import Console, align, status  # noqa: E402
from pendulum_telemetry.protocol import HOST_BAUD, FrameParser, decode_telemetry  # noqa: E402

# Measured values (control.md, "Messwerte")
J_DEFAULT = 0.00249      # I_p + I_w, kg m^2
MGL_DEFAULT = 0.2207     # N m
R_DEFAULT = 4.8          # Ohm per phase
KE_DEFAULT = 0.138       # V/(rad/s)
TAU_M_DEFAULT = 0.0695   # s, clamped-pendulum voltage steps
U0_DEFAULT = 0.12        # V, offset of the k_e line (friction + dead time)
PIVOT_FRICTION_DEFAULT = 0.0012  # N m, from the swing decay (1.2 deg per period = 4 * tau_f / mgl)


# ---------------------------------------------------------------- recording

class Telemetry(threading.Thread):
    """Reads the Nucleo's telemetry in the background; marks the first frame after a command."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, HOST_BAUD, timeout=0.05)
        self.ser.reset_input_buffer()
        self.rows = []          # (host_t, t_us, pend_counts, fly_counts, pend_ppr, fly_ppr, marker)
        self.lock = threading.Lock()
        self.marker = ""
        self.running = True

    def mark(self, text):
        with self.lock:
            self.marker = text

    def run(self):
        parser = FrameParser()
        while self.running:
            for f in parser.feed(self.ser.read(4096)):
                s = decode_telemetry(f)  # v3 (100 Hz) or v2 (200 Hz, older firmware)
                if s is None:
                    continue
                with self.lock:
                    self.rows.append((time.time(), s.t_us, s.pend_counts, s.fly_counts,
                                      s.pend_ppr, s.fly_ppr, self.marker))
                    self.marker = ""

    def recent(self, seconds):
        with self.lock:
            if not self.rows:
                return []
            t_end = self.rows[-1][0]
            return [r for r in self.rows if r[0] >= t_end - seconds]

    def stop(self):
        self.running = False
        self.join(1.0)
        self.ser.close()


def wait_still(tel, log, still_s=1.5, max_counts=2, timeout_s=40.0):
    """Wait until pendulum and wheel have not moved by more than max_counts for still_s."""
    t_end = time.time() + timeout_s
    while time.time() < t_end:
        time.sleep(0.25)
        rows = tel.recent(still_s)
        if len(rows) < still_s * 75:  # at least 3/4 of the 100 Hz telemetry (v3)
            continue
        pend = [r[2] for r in rows]
        fly = [r[3] for r in rows]
        if max(pend) - min(pend) <= max_counts and max(fly) - min(fly) <= max_counts:
            return True
    log("  pendulum not at rest after %.0f s, continuing anyway" % timeout_s)
    return False


def record(args, log):
    tel = Telemetry(args.nucleo)
    tel.start()
    time.sleep(0.5)
    if not tel.rows:
        tel.stop()
        log("No telemetry from the Nucleo: port right? GUI closed?")
        return None
    con = Console(args.esc, log)
    try:
        state, aligned, _, _, out = status(con)
        for line in out:
            log(f"  {line}")
        if state is None:
            log("No answer from the ESC bench console.")
            return None
        if state == "FAULT":
            log("ESC in FAULT: clear it with X first.")
            return None
        if not aligned:
            log("Aligning (wheel moves for about 3 s) ...")
            if not align(con, log):
                return None
        pulses = []
        for k in range(args.repeats):
            for v in args.volts:
                log(f"Waiting for rest ...")
                wait_still(tel, log)
                log(f"Pulse {v:+.2f} V for {args.ms} ms")
                tel.mark(f"{v:g}")
                con.send(f"S{v:g} {args.ms}")
                for line in con.lines(args.ms / 1000.0 + 1.0):
                    if line.startswith("M,") or line.startswith("step ") and "V for" in line:
                        continue
                    if line.startswith("step done"):
                        break
                    if line.startswith("FAULT") or line.startswith("cannot") or line.startswith("setpoint"):
                        log(f"  {line}; stopping")
                        con.send("X")
                        raise RuntimeError(line)
                pulses.append(v)
        log("Waiting for rest ...")
        wait_still(tel, log)
    except KeyboardInterrupt:
        log("Interrupted, sending X")
        con.send("X")
    except RuntimeError:
        pass
    finally:
        con.close()
        tel.stop()

    path = Path(args.csv or time.strftime("iw_%Y%m%d_%H%M%S.csv"))
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_t", "t_us", "pend_counts", "fly_counts", "pend_ppr", "fly_ppr", "pulse_volts"])
        w.writerows(tel.rows)
    log(f"Raw data: {path}  ({len(tel.rows)} samples, pulses {pulses})")
    return path


# ---------------------------------------------------------------- evaluation

def load(path):
    rows = list(csv.DictReader(open(path)))
    t = np.array([int(r["t_us"]) for r in rows], float)
    t = (t - t[0]) / 1e6
    cpr_p = 4 * int(rows[0]["pend_ppr"])
    cpr_f = 4 * int(rows[0]["fly_ppr"])
    th = np.array([int(r["pend_counts"]) for r in rows]) * 2 * math.pi / cpr_p
    ph = np.array([int(r["fly_counts"]) for r in rows]) * 2 * math.pi / cpr_f
    marks = [(i, float(r["pulse_volts"])) for i, r in enumerate(rows) if r["pulse_volts"]]
    return t, th, ph, marks


def onset(t, ph, i_mark, search_s=0.3):
    """Pulse start: sqrt(|dphi|) rises linearly from the start (constant acceleration)."""
    i0 = max(i_mark - 10, 0)
    base = ph[i0]
    idx = np.where((t >= t[i0]) & (t <= t[i0] + search_s))[0]
    moved = idx[np.abs(ph[idx] - base) > 3 * 2 * math.pi / 8192]
    if len(moved) == 0:
        return None
    j = moved[0]
    sel = np.arange(j, min(j + 6, len(t)))
    r = np.sqrt(np.abs(ph[sel] - base))
    a, b = np.polyfit(t[sel], r, 1)
    t0 = -b / a
    return t0 if t[i0] <= t0 <= t[j] else t[j - 1]


def double_integral(t, y):
    first = np.concatenate([[0.0], np.cumsum((y[1:] + y[:-1]) / 2 * np.diff(t))])
    return np.concatenate([[0.0], np.cumsum((first[1:] + first[:-1]) / 2 * np.diff(t))])


def slope(t, y, tc, half_s=0.015):
    sel = (t >= tc - half_s) & (t <= tc + half_s)
    return np.polyfit(t[sel], y[sel], 1)[0]


def evaluate(path, a, log):
    t, th, ph, marks = load(path)
    log(f"{path}: {len(t)} samples, {len(marks)} pulses")
    results = []
    for i_mark, volts in marks:
        t0 = onset(t, ph, i_mark)
        if t0 is None:
            log(f"  pulse {volts:+g} V: no wheel motion found")
            continue
        i_start = np.searchsorted(t, t0) - 1
        sel = (t >= t[i_start]) & (t <= t0 + a.window_s)
        tt, dth, dph = t[sel], th[sel] - th[i_start], ph[sel] - ph[i_start]
        # External torques: gravity and Coulomb friction in the pendulum bearing
        thd = np.gradient(dth, tt)
        g = -a.mgl * double_integral(tt, np.sin(dth)) - a.pivot_friction * double_integral(tt, np.sign(thd))
        # J * dth + I_w * dph = g + L0 * t (L0: momentum at the start, ~0 from rest)
        #   -> I_w with J fixed; also J and I_w together as a check
        tr = tt - tt[0]
        (iw, l0), *_ = np.linalg.lstsq(np.vstack([dph, -tr]).T, g - a.J * dth, rcond=None)
        (j2, iw2, _), *_ = np.linalg.lstsq(np.vstack([dth, dph, -tr]).T, g, rcond=None)
        resid = g - a.J * dth - iw * dph + l0 * tr
        # k_t from the wheel's absolute momentum at the end of the pulse
        s = 1.0 if iw > 0 else -1.0             # phi counted against theta -> flip phi
        t_end = t0 + a.ms / 1000.0
        kt_direct = float("nan")
        if t_end + 0.02 < t[-1]:
            w_abs = slope(t, th, t_end) + s * slope(t, ph, t_end)
            i_e = np.searchsorted(t, t_end)
            dphi_pulse = abs(ph[i_e] - ph[i_start])
            volt_s = (abs(volts) - a.u0) * a.ms / 1000.0 - a.ke * dphi_pulse
            kt_direct = a.R * abs(iw) * abs(w_abs) / volt_s if volt_s > 0 else float("nan")
        results.append((volts, abs(iw), j2, abs(iw2), kt_direct, s))
        log(f"  pulse {volts:+5.2f} V at {t0:7.3f} s: I_w {abs(iw):.6f}  (joint fit J {j2:.5f}, I_w {abs(iw2):.6f})  "
            f"pendulum {np.degrees(dth).min():+6.1f}..{np.degrees(dth).max():+6.1f} deg, "
            f"wheel {np.degrees(dph[-1]):+7.0f} deg, residual {np.sqrt(np.mean(resid ** 2)) * 1e5:.2f}e-5 kg m^2 rad, "
            f"k_t direct {kt_direct:.3f}")
    if not results:
        return
    iws = np.array([r[1] for r in results])
    kts = np.array([r[4] for r in results if not math.isnan(r[4])])
    iw = iws.mean()
    kt_tau = iw * a.R / (a.ke * a.tau_m)
    log("")
    log(f"I_w = {iw:.6f} kg m^2  (spread {iws.std():.6f}, {len(iws)} pulses)")
    log(f"I_p = J - I_w = {a.J - iw:.6f} kg m^2")
    log(f"k_t from tau_m = I_w R / (k_e tau_m): {kt_tau:.3f} N m/A  = {kt_tau / a.ke:.2f} k_e  (theory 1.5 k_e)")
    if len(kts):
        log(f"k_t direct from the pulses:           {kts.mean():.3f} N m/A  = {kts.mean() / a.ke:.2f} k_e  (spread {kts.std():.3f})")
    log("Encoders count " + ("in the same direction" if results[0][5] > 0 else "in opposite directions")
        + " (wheel relative to pendulum vs pendulum).")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("nucleo", nargs="?", help="Nucleo port (telemetry), e.g. /dev/cu.usbmodem11403")
    ap.add_argument("esc", nargs="?", help="ESC port (bench console), e.g. /dev/cu.usbmodem11103")
    ap.add_argument("--volts", type=float, nargs="+", default=[2.0, -2.0], help="pulse voltages, alternated")
    ap.add_argument("--ms", type=int, default=300, help="pulse length in ms")
    ap.add_argument("--repeats", type=int, default=3, help="how often the voltage list is repeated")
    ap.add_argument("--window-s", type=float, default=0.4, help="evaluation window after the pulse start")
    ap.add_argument("--csv", help="raw data file (default iw_<time>.csv)")
    ap.add_argument("--analyze", help="only evaluate an existing raw data file")
    ap.add_argument("--J", type=float, default=J_DEFAULT, help="I_p + I_w in kg m^2")
    ap.add_argument("--mgl", type=float, default=MGL_DEFAULT, help="m g l in N m")
    ap.add_argument("--R", type=float, default=R_DEFAULT, help="phase resistance in Ohm")
    ap.add_argument("--ke", type=float, default=KE_DEFAULT, help="k_e in V/(rad/s)")
    ap.add_argument("--tau-m", type=float, default=TAU_M_DEFAULT, help="mechanical time constant in s")
    ap.add_argument("--u0", type=float, default=U0_DEFAULT, help="voltage offset of the k_e line in V")
    ap.add_argument("--pivot-friction", type=float, default=PIVOT_FRICTION_DEFAULT,
                    help="Coulomb friction in the pendulum bearing in N m")
    args = ap.parse_args()

    if args.analyze:
        evaluate(args.analyze, args, print)
        return 0
    if not (args.nucleo and args.esc):
        ap.error("Nucleo and ESC port needed (or --analyze)")
    path = record(args, print)
    if path is None:
        return 1
    evaluate(path, args, print)
    return 0


if __name__ == "__main__":
    sys.exit(main())
