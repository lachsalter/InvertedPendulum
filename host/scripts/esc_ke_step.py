#!/usr/bin/env python3
"""Measure the back-EMF constant k_e with voltage steps on the ESC bench console.

The ESC must run the bench build (BENCH_MODE). Each step applies a q-axis voltage
u_q for a fixed time; at the end the wheel runs at a steady speed where
    u_q = R * i_q + k_e * omega
with i_q only covering friction. A straight line through (u_q, omega) of several
steps gives k_e = 1 / slope; the offset (friction) drops out.

omega is taken from the angle column (unwrapped encoder angle) by a linear fit over
the last part of each step. The ESC's speed column is a 1 ms count difference
(0.77 rad/s per count) and only shown for comparison.

Setup: pendulum clamped (the reaction torque would swing it), Nucleo on (it powers
the encoder), 12 V on the ESC, wheel free, no other program on the ESC's port.

Run from host/:
    uv run python scripts/esc_ke_step.py /dev/cu.usbmodem11103
    uv run python scripts/esc_ke_step.py /dev/cu.usbmodem11103 --volts 1 2 3 --ms 3000
    uv run python scripts/esc_ke_step.py /dev/cu.usbmodem11103 --status    # only print '?', no motion
"""
import argparse
import csv
import sys
import time

import numpy as np
import serial

DEFAULT_VOLTS = [1.0, 1.5, 2.0, 2.5, 3.0, -1.0, -1.5, -2.0, -2.5, -3.0]
MONITOR_HEADER = "M,t_ms,setpoint,u_q_V,speed_rad_s,angle_rad,vbus_V"


class Console:
    """Line-based access to the ESC bench console."""

    def __init__(self, port, log):
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.buf = b""
        self.log = log
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def send(self, cmd):
        self.ser.write((cmd + "\r\n").encode())
        self.ser.flush()
        self.log(f"> {cmd}")

    def lines(self, timeout_s):
        """Yield received lines until timeout_s has passed without the caller stopping."""
        t_end = time.time() + timeout_s
        while time.time() < t_end:
            self.buf += self.ser.read(4096)
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if line:
                    yield line

    def query(self, cmd, timeout_s=0.5):
        self.send(cmd)
        return list(self.lines(timeout_s))

    def close(self):
        self.ser.close()


def status(con):
    """Parse '?': returns (state, aligned, speed_rad_s, vbus_v, raw lines)."""
    out = con.query("?")
    state, aligned, speed, vbus = None, False, None, None
    for line in out:
        if line.startswith("state ") and "," in line:
            parts = dict(p.strip().split(" ", 1) for p in line.split(",") if " " in p.strip())
            state = parts.get("state")
            speed = float(parts.get("speed", "nan").split()[0])
            vbus = float(parts.get("vbus", "nan").split()[0])
        if line.startswith("aligned:"):
            aligned = True
    return state, aligned, speed, vbus, out


def align(con, log):
    con.send("A")
    for line in con.lines(8.0):
        if line.startswith("M,") or line == MONITOR_HEADER:
            continue
        log(f"  {line}")
        if line.startswith("aligned:"):
            return True
        if line.startswith("FAULT") or line.startswith("cannot"):
            return False
    log("  alignment: no answer within 8 s")
    return False


def wait_until_stopped(con, log, timeout_s=15.0, threshold=0.5):
    """After a step the outputs are off and the wheel coasts; wait until it stands."""
    t_end = time.time() + timeout_s
    still = 0
    while time.time() < t_end:
        time.sleep(0.5)
        _, _, speed, _, _ = status(con)
        still = still + 1 if speed is not None and abs(speed) < threshold else 0
        if still >= 3:  # three readings in a row, the speed column is noisy
            return True
    log("  wheel still turning, continuing anyway")
    return False


def run_step(con, volts, ms, log):
    """One step; returns the list of monitor samples (t_ms, setpoint, u_q, speed, angle, vbus)."""
    con.send(f"S{volts:g} {ms}")
    samples = []
    for line in con.lines(ms / 1000.0 + 3.0):
        if line.startswith("M,") and line != MONITOR_HEADER:
            try:
                samples.append(tuple(float(v) for v in line.split(",")[1:7]))
            except ValueError:
                pass
            continue
        if line == MONITOR_HEADER:
            continue
        log(f"  {line}")
        if line.startswith("step done"):
            return samples, None
        if line.startswith("FAULT") or line.startswith("cannot") or line.startswith("setpoint") \
                or line.startswith("usage"):
            return samples, line
    return samples, "no 'step done' received"


def steady_speed(samples, window_ms):
    """Speed over the last window_ms of a step: slope of angle over time, plus checks."""
    t = np.array([s[0] for s in samples])
    ang = np.array([s[4] for s in samples])
    spd = np.array([s[3] for s in samples])
    sel = t >= t[-1] - window_ms
    if sel.sum() < 10:
        return None
    ts, angs = t[sel] / 1000.0, ang[sel]
    omega = np.polyfit(ts, angs, 1)[0]
    # steady state check: speed in the first and second half of the window
    half = ts[0] + (ts[-1] - ts[0]) / 2
    a, b = ts < half, ts >= half
    om_a = np.polyfit(ts[a], angs[a], 1)[0]
    om_b = np.polyfit(ts[b], angs[b], 1)[0]
    return {
        "omega": omega,
        "drift": om_b - om_a,
        "speed_col": spd[sel].mean(),
        "speed_col_std": spd[sel].std(),
        "u_q": np.mean([s[2] for s in np.array(samples)[sel]]),
        "vbus": np.mean([s[5] for s in np.array(samples)[sel]]),
        "n": int(sel.sum()),
    }


def fit(points, label, log):
    """omega = a * u_q + b  ->  k_e = 1 / a; also the offset in volts (-b / a)."""
    if len(points) < 2:
        log(f"{label}: not enough steps for a fit")
        return None
    u = np.array([p[0] for p in points])
    w = np.array([p[1] for p in points])
    a, b = np.polyfit(u, w, 1)
    resid = w - (a * u + b)
    k_e = abs(1.0 / a)
    offset_v = -b / a
    direction = "" if a > 0 else "   (wheel turns against the sign of u_q)"
    log(f"{label}: k_e = {k_e:.4f} V/(rad/s)   offset {offset_v:+.3f} V   "
        f"residual rms {np.sqrt(np.mean(resid ** 2)):.3f} rad/s   ({len(points)} steps){direction}")
    return k_e, offset_v


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("port", help="ESC serial port, e.g. /dev/cu.usbmodem11103")
    ap.add_argument("--volts", type=float, nargs="+", default=DEFAULT_VOLTS, help="step voltages in V")
    ap.add_argument("--ms", type=int, default=3000, help="duration of each step in ms (max 10000)")
    ap.add_argument("--window-ms", type=float, default=1000, help="steady-state window at the end of a step")
    ap.add_argument("--csv", default=None, help="raw monitor samples (default ke_<time>.csv)")
    ap.add_argument("--status", action="store_true", help="only print the status ('?'), no motion")
    args = ap.parse_args()

    log = print
    con = Console(args.port, log)
    try:
        state, aligned, speed, vbus, out = status(con)
        for line in out:
            log(f"  {line}")
        if state is None:
            log("No status answer: bench build flashed? Port right? Another program on the port?")
            return 1
        if args.status:
            return 0
        if state == "FAULT":
            log("ESC in FAULT: clear it with X first (and remove the cause).")
            return 1
        if not aligned:
            log("Aligning (wheel moves for about 3 s) ...")
            if not align(con, log):
                log("Alignment failed, stopping.")
                return 1

        csv_path = args.csv or time.strftime("ke_%Y%m%d_%H%M%S.csv")
        results = []
        with open(csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["step", "volts_cmd", "t_ms", "setpoint", "u_q_V", "speed_rad_s", "angle_rad", "vbus_V"])
            for i, v in enumerate(args.volts, 1):
                log(f"Step {i}/{len(args.volts)}: {v:+.2f} V for {args.ms} ms")
                samples, error = run_step(con, v, args.ms, log)
                for s in samples:
                    writer.writerow([i, v, *s])
                if error:
                    log(f"  aborted: {error}")
                    con.send("X")
                    break
                r = steady_speed(samples, args.window_ms)
                if r is None:
                    log("  too few samples")
                else:
                    results.append((v, r))
                    log(f"  omega {r['omega']:+8.3f} rad/s (speed column {r['speed_col']:+.2f} ± {r['speed_col_std']:.2f}), "
                        f"drift in window {r['drift']:+.3f} rad/s, vbus {r['vbus']:.2f} V")
                wait_until_stopped(con, log)
        log(f"Raw data: {csv_path}")

        if not results:
            return 1
        log("")
        log(f"{'u_q V':>7} {'omega rad/s':>12} {'u_q/omega':>10} {'drift':>7}")
        for v, r in results:
            log(f"{r['u_q']:+7.2f} {r['omega']:+12.3f} {r['u_q'] / r['omega'] if r['omega'] else float('nan'):10.4f} "
                f"{r['drift']:+7.3f}")
        log("")
        pos = [(r["u_q"], r["omega"]) for v, r in results if v > 0]
        neg = [(r["u_q"], r["omega"]) for v, r in results if v < 0]
        fit(pos, "positive steps", log)
        fit(neg, "negative steps", log)
        fit([(abs(u), abs(w)) for u, w in pos + neg], "both (magnitudes)", log)
        return 0
    except KeyboardInterrupt:
        log("Interrupted, sending X")
        con.send("X")
        return 1
    finally:
        con.close()


if __name__ == "__main__":
    sys.exit(main())
