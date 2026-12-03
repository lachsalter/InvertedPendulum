#!/usr/bin/env python3
"""Measure the breakaway voltage of the wheel (cogging plus static friction) on the ESC bench console.

The motor's cogging torque holds the rotor in one of its detents; together with the
static friction of the wheel bearing it forms a dead band around zero speed. For the
controller the relevant quantity is the voltage u_q it takes to get the wheel moving,
because the controller's output is a voltage (the ESC's dead time also acts there).

Each run ramps u_q from 0 in small steps until the wheel has turned by --break-counts,
then switches off; the wheel coasts into a detent. Runs go in blocks of the same
direction (--block), so the wheel walks across many detents. The wheel goes through
three phases, which the evaluation reports per run and per direction:
  - dead band: below the onset voltage nothing moves (first motion = 2 counts),
  - elastic creep: the wheel gives way step by step and settles at every voltage
    (slope in V/rad), until it snaps by SNAP_COUNTS or more into the next position,
  - runaway: it reaches --break-counts (end voltage).
The rest positions after coasting give the cogging period (number of detents per turn).

Setup: pendulum clamped or hanging freely, Nucleo on (encoder power), ESC bench build, 12 V,
wheel free, no other program on the ESC's port. A hanging pendulum is fine: until the wheel
breaks away, motor torque and cogging torque cancel inside the motor and the pendulum feels
nothing. Afterwards it swings slightly (about 0.13 x the wheel's motion); the pause between
runs (--pause) lets that die out, since a swinging pendulum would load the detent.

Run from host/:
    uv run python scripts/esc_cogging.py /dev/cu.usbmodem11103
    uv run python scripts/esc_cogging.py /dev/cu.usbmodem11103 --runs 40 --csv ../measurements/<file>.csv
    uv run python scripts/esc_cogging.py --analyze ../measurements/<file>.csv
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from esc_ke_step import MONITOR_HEADER, Console, align, status  # noqa: E402

COUNTS_PER_REV = 8192
COUNT_RAD = 2 * math.pi / COUNTS_PER_REV
TORQUE_PER_VOLT = 0.033      # N m/V, measurements/README.md (k_t / R)
U0 = 0.12                    # V, offset of the k_e line (friction + dead time)
SNAP_COUNTS = 15             # jump between two voltage steps that counts as a snap


def read_monitor(con, seconds):
    """Monitor samples (t_ms, setpoint, u_q, speed, angle, vbus) and other lines within `seconds`."""
    samples, other = [], []
    for line in con.lines(seconds):
        if line.startswith("M,") and line != MONITOR_HEADER:
            try:
                samples.append(tuple(float(v) for v in line.split(",")[1:7]))
            except ValueError:
                pass
        elif line != MONITOR_HEADER:
            other.append(line)
    return samples, other


def angle_now(con):
    """Encoder angle from the status line (also available while the outputs are off)."""
    for line in con.query("?"):
        if line.startswith("state ") and "angle" in line:
            return float(line.split("angle")[1].split()[0])
    return None


def wait_rest(con, timeout_s=10.0):
    """After switching off, the wheel coasts into a detent; wait until the angle stays put."""
    last = None
    t_end = time.time() + timeout_s
    while time.time() < t_end:
        time.sleep(0.3)
        a = angle_now(con)
        if a is not None and last is not None and abs(a - last) < 0.5 * COUNT_RAD:
            return a
        last = a
    return last


def ramp(con, sign, args, log):
    """One run: raise |u_q| until the wheel breaks away. Returns (samples with u_cmd, u_break or None)."""
    rows = []
    angle0 = None
    u = 0.0
    while u < args.u_max - 1e-9:
        u = round(u + args.du, 4)
        con.send(f"S{sign * u:.4f} {int(args.dt * 1000) + 500}")  # longer than dt: the ramp never drops to 0
        samples, other = read_monitor(con, args.dt)
        for line in other:
            if line.startswith("FAULT") or line.startswith("cannot") or line.startswith("setpoint"):
                log(f"  {line}")
                con.send("X")
                return rows, None, True
        for s in samples:
            if angle0 is None:
                angle0 = s[4]
            rows.append((sign * u, *s))
            if abs(s[4] - angle0) > args.break_counts * COUNT_RAD:
                con.send("X")
                return rows, u, False
    con.send("X")
    return rows, None, False


def record(args, log):
    con = Console(args.esc, log)
    path = Path(args.csv or time.strftime("cogging_%Y%m%d_%H%M%S.csv"))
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
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["run", "direction", "u_cmd", "t_ms", "setpoint", "u_q_V", "speed_rad_s", "angle_rad",
                        "vbus_V", "rest_angle_before", "u_break"])
            for run in range(1, args.runs + 1):
                sign = 1 if ((run - 1) // args.block) % 2 == 0 else -1
                time.sleep(args.pause)
                rest = wait_rest(con)
                rows, u_break, fault = ramp(con, sign, args, log)
                for r in rows:
                    w.writerow([run, sign, *r, rest, "" if u_break is None else u_break])
                f.flush()
                log(f"Run {run:3d} {'+' if sign > 0 else '-'}: rest {rest:9.4f} rad, "
                    + (f"breakaway at {u_break:.3f} V" if u_break is not None else "no breakaway"))
                if fault:
                    break
            wait_rest(con)
    except KeyboardInterrupt:
        log("Interrupted, sending X")
        con.send("X")
    finally:
        con.close()
    log(f"Raw data: {path}")
    return path


def run_profile(rs):
    """Per voltage step of one run: (|u|, deflection at the step's end, motion within its last half), counts."""
    steps = {}
    rest = float(rs[0]["rest_angle_before"])
    for r in rs:
        steps.setdefault(abs(float(r["u_cmd"])), []).append((float(r["angle_rad"]) - rest) / COUNT_RAD)
    out = []
    for u, a in sorted(steps.items()):
        half = a[len(a) // 2:]
        out.append((u, abs(a[-1]), abs(half[-1] - half[0])))
    return out


def phases(prof):
    """Three phases of one run from its voltage profile:
    onset   first step with >= 2 counts deflection (end of the dead band),
    snap    first step where the deflection grows by >= SNAP_COUNTS at once (the wheel jumps
            out of its detent); returns (u, deflection before the jump), or None,
    slope   V/rad of the elastic creep before the snap (static steps only)."""
    onset = next((u for u, defl, _ in prof if defl >= 2), None)
    snap = None
    prev = 0.0
    for u, defl, _ in prof:
        if defl - prev >= SNAP_COUNTS:
            snap = (u, prev)
            break
        prev = defl
    u_snap = snap[0] if snap else math.inf
    pts = [(u, defl) for u, defl, moving in prof if moving < 1 and defl >= 2 and u < u_snap]
    slope = None
    if len(pts) >= 4 and np.ptp([p[1] for p in pts]) > 2:
        slope = np.polyfit([p[1] * COUNT_RAD for p in pts], [p[0] for p in pts], 1)[0]
    return onset, snap, slope


def stats(values, fmt=".3f"):
    v = np.array([x for x in values if x is not None])
    if not len(v):
        return "-"
    return f"median {np.median(v):{fmt}} (min {v.min():{fmt}}, max {v.max():{fmt}}, n {len(v)})"


def evaluate(path, log):
    rows = list(csv.DictReader(open(path)))
    runs = {}
    for r in rows:
        runs.setdefault(int(r["run"]), []).append(r)
    res = []
    rests = []
    for run, rs in sorted(runs.items()):
        d = int(rs[0]["direction"])
        rests.append(float(rs[0]["rest_angle_before"]))
        onset, snap, slope = phases(run_profile(rs))
        u_end = float(rs[0]["u_break"]) if rs[0]["u_break"] else None
        res.append((run, d, onset, snap, u_end, slope))

    nan = float("nan")
    log(f"{path}: {len(runs)} runs")
    log("  onset: first motion (2 counts); snap: wheel jumps >= %d counts at once, with the static"
        " deflection before it; end: turned %s (runs away)" % (SNAP_COUNTS, "the break distance"))
    log("  run dir  onset V   snap V  before snap        end V  creep V/rad")
    for run, d, onset, snap, ue, sl in res:
        su, sd = snap if snap else (nan, nan)
        log(f"  {run:3d} {d:+d}   {onset if onset is not None else nan:6.3f}  {su:6.3f}  {sd:4.0f} counts ({sd * 360 / COUNTS_PER_REV:4.2f} deg)"
            f"  {ue if ue is not None else nan:6.3f}  {sl if sl is not None else nan:6.1f}")
    for d, name in ((1, "positive u_q"), (-1, "negative u_q"), (0, "both")):
        sel = [r for r in res if d == 0 or r[1] == d]
        if not sel:
            continue
        log(f"  {name}:")
        log(f"    onset              {stats(r[2] for r in sel)} V")
        log(f"    snap               {stats(r[3][0] if r[3] else None for r in sel)} V")
        log(f"    deflection before  {stats((r[3][1] if r[3] else None for r in sel), ".0f")} counts")
        log(f"    runs away (end)    {stats(r[4] for r in sel)} V")
        log(f"    creep slope        {stats((r[5] for r in sel), ".1f")} V/rad")
    ends = [r[4] for r in res if r[4] is not None]
    if ends:
        lo, med, hi = np.percentile(ends, [10, 50, 90])
        log(f"  torque estimate (u - {U0} V) x {TORQUE_PER_VOLT} N m/V at the end voltage: "
            f"median {(med - U0) * TORQUE_PER_VOLT * 1e3:.1f} mN m, 10..90 % "
            f"{max(lo - U0, 0) * TORQUE_PER_VOLT * 1e3:.1f}..{(hi - U0) * TORQUE_PER_VOLT * 1e3:.1f} mN m"
            " (uncertain: below 0.1 A the dead time eats part of u_q)")

    r = np.array(rests[1:])
    span = (r.max() - r.min()) / COUNT_RAD if len(r) else 0
    log(f"  rest positions span {span:.0f} counts ({span * 360 / COUNTS_PER_REV:.1f} deg)")
    if len(r) >= 8 and span > 3 * COUNTS_PER_REV / 20:
        def clustering(n):
            return abs(np.mean(np.exp(1j * n * r)))
        best = max(range(20, 400), key=clustering)
        log(f"  rest positions cluster best with {best} detents per turn ({360 / best:.2f} deg; resolution about "
            f"+-{COUNTS_PER_REV / span / 2:.0f}/turn with this span), "
            f"clustering {clustering(best):.2f} (1 = all in the same detent phase, ~{1 / math.sqrt(len(r)):.2f} for random)")
        log("  clustering for the motor's candidates: "
            + ", ".join(f"{n}/turn {clustering(n):.2f}" for n in (22, 24, 44, 48, 264)))
    else:
        log("  rest positions span too little to determine the cogging period")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("esc", nargs="?", help="ESC port (bench console), e.g. /dev/cu.usbmodem11103")
    ap.add_argument("--runs", type=int, default=40, help="number of ramps")
    ap.add_argument("--block", type=int, default=5, help="runs in the same direction before it changes")
    ap.add_argument("--du", type=float, default=0.005, help="ramp step in V")
    ap.add_argument("--dt", type=float, default=0.2, help="time per ramp step in s")
    ap.add_argument("--u-max", type=float, default=0.6, help="end of the ramp in V")
    ap.add_argument("--pause", type=float, default=3.0, help="pause before each run in s (pendulum settles)")
    ap.add_argument("--break-counts", type=int, default=120, help="motion that ends a run (counts, 120 = 5 deg)")
    ap.add_argument("--csv", help="raw data file (default cogging_<time>.csv)")
    ap.add_argument("--analyze", help="only evaluate an existing raw data file")
    args = ap.parse_args()

    if args.analyze:
        evaluate(args.analyze, print)
        return 0
    if not args.esc:
        ap.error("ESC port needed (or --analyze)")
    path = record(args, print)
    if path is None:
        return 1
    evaluate(path, print)
    return 0


if __name__ == "__main__":
    sys.exit(main())
