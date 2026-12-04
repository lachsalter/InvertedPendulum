#!/usr/bin/env python3
"""Pendulum angle theta from the BMX160 at the pendulum tip, checked against the encoder.

The pendulum turns about a fixed axis, so the IMU sees a 1-D problem:

- gyro: theta_dot = n . omega - b_g, with n the pivot axis in sensor coordinates
  (scaled so it maps onto the encoder's rate) and b_g the gyro bias;
- accelerometer: the sensor sits at P = (p_r, p_t) from the pivot (r: along the arm, away
  from the pivot; t: direction of increasing theta). In the arm frame it measures

      f_r = g cos(theta) - theta_dot^2 p_r - theta_ddot p_t
      f_t = -g sin(theta) - theta_dot^2 p_t + theta_ddot p_r

  so the gravity part, and with it theta, follows from f, theta_dot and theta_ddot
  (compensated accelerometer angle). Without compensation the error is about
  (r / g) theta_ddot, close to a radian for a wheel kick while balancing.
- fusion: complementary filter with gyro bias estimate,
      e = theta_acc - theta_hat
      theta_hat += (theta_dot - b_hat + k_P e) dt,   b_hat -= k_I e dt
  (theta_dot integrated with the trapezoid rule)
  with k_P = 1 / tau and k_I = k_P^2 / 4.

Calibration (fitted against the encoder, least squares): n and b_g from the encoder's
rate; the time lag of the IMU samples (cross-correlation of the rates); then, linear in
its unknowns, the mounting angle delta of the sensor axes in the swing plane, an overall
accelerometer scale, P and the accelerometer offsets. The fit needs a recording with a
wide range of theta and some dynamics: rest hanging (~10 s), a slow full turn by hand,
free swings from about 90 deg and from near upright.

The estimator itself is causal and uses the IMU only (theta_ddot from a low-passed
difference of the gyro rate), as the F4 would run it. The encoder is the reference for
the error statistics, compared at the IMU samples' physical times (stamps minus the lag);
the lag itself is reported separately, it is the extra delay a controller would see.

Record (Nucleo port, from host/), then evaluate:
    uv run pendulum-telemetry COM11 --csv tel.csv --imu-csv imu.csv --seconds 60
    uv run python scripts/imu_theta.py tel.csv imu.csv --save calib.json --plot
    uv run python scripts/imu_theta.py tel2.csv imu2.csv --calib calib.json --plot
    uv run python scripts/imu_theta.py tel2.csv imu2.csv --calib calib.json --cpp   # block for app.cpp

The encoder angle comes from the telemetry's theta if the pendulum was zeroed during the
whole recording, otherwise from the counts, assuming the recording starts hanging at rest.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from pendulum_telemetry.protocol import STANDARD_GRAVITY  # noqa: E402

G = STANDARD_GRAVITY
FLAG_ZEROED = 0x04
RAW_LIMIT = 32767          # |raw| at or beyond this: saturated
LAG_RANGE_S = 0.040        # searched IMU lag, +-
LAG_STEP_S = 0.0005
MIN_RATE_STD = 0.3         # rad/s: below, the recording has too little motion for the gyro fit


# ---------------------------------------------------------------- loading

def _unwrap_us(t_raw: np.ndarray) -> np.ndarray:
    """uint32 microsecond stamps -> int64, continuous across the 2^32 wrap."""
    d = np.diff(t_raw.astype(np.int64)) % (1 << 32)
    return np.concatenate(([0], np.cumsum(d))) + int(t_raw[0])


def _signed32(x: int) -> int:
    return ((x + (1 << 31)) % (1 << 32)) - (1 << 31)


def _read_csv(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f"{path}: no data rows")
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def load(tel_path, imu_path):
    """Both recordings on one time axis in seconds (origin: first telemetry frame)."""
    tel = _read_csv(tel_path)
    imu = _read_csv(imu_path)

    t_tel_us = _unwrap_us(tel["t_us"].astype(np.uint32))
    t_imu_us = _unwrap_us(imu["t_us"].astype(np.uint32))
    origin = t_tel_us[0]
    t_imu_us = t_imu_us - t_imu_us[0] + _signed32(int(imu["t_us"][0]) - int(tel["t_us"][0])) + origin
    t_tel = (t_tel_us - origin) * 1e-6
    t_imu = (t_imu_us - origin) * 1e-6

    zeroed = bool(np.all(tel["flags"].astype(int) & FLAG_ZEROED))
    if zeroed:
        theta = np.unwrap(tel["theta"])
        source = "telemetry theta (zeroed)"
    else:
        cpr = 4 * tel["pend_ppr"]
        rest = np.median(tel["pend_counts"][t_tel < t_tel[0] + 0.5])
        theta = 2 * np.pi * (tel["pend_counts"] - rest) / cpr + np.pi
        source = "encoder counts, assuming the recording starts hanging at rest (not zeroed)"

    acc_raw = np.column_stack([imu["acc_x"], imu["acc_y"], imu["acc_z"]])
    gyr_raw = np.column_stack([imu["gyr_x"], imu["gyr_y"], imu["gyr_z"]])
    f = acc_raw * (imu["acc_fs_g"][:, None] * G / 32768)
    w = gyr_raw * np.radians(imu["gyr_fs_dps"][:, None] / 32800)
    saturated = (np.abs(acc_raw) >= RAW_LIMIT).any(axis=1) | (np.abs(gyr_raw) >= RAW_LIMIT).any(axis=1)
    return {"t_tel": t_tel, "theta_enc": theta, "t_imu": t_imu, "f": f, "w": w,
            "saturated": saturated, "source": source}


# ---------------------------------------------------------------- signal helpers

def smooth(y: np.ndarray, sigma: float) -> np.ndarray:
    """Zero-phase Gaussian smoothing, sigma in samples."""
    if sigma <= 0:
        return y.copy()
    half = int(math.ceil(4 * sigma))
    k = np.exp(-0.5 * (np.arange(-half, half + 1) / sigma) ** 2)
    k /= k.sum()
    padded = np.pad(y, half, mode="edge")
    return np.convolve(padded, k, mode="valid")


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def encoder_at(d, t, smooth_samples=1.5):
    """Encoder angle and rate at times t (zero-phase smoothed rate, no lag)."""
    th = smooth(d["theta_enc"], smooth_samples)
    rate = np.gradient(th, d["t_tel"])
    return np.interp(t, d["t_tel"], d["theta_enc"]), np.interp(t, d["t_tel"], rate)


def plane_basis(n_hat):
    """u, v in the swing plane with u x v = n_hat (same handedness as r x t = n_hat)."""
    a = np.eye(3)[np.argmin(np.abs(n_hat))]  # sensor axis least aligned with the pivot axis
    u = a - (a @ n_hat) * n_hat
    u /= np.linalg.norm(u)
    v = np.cross(n_hat, u)
    return u, v


# ---------------------------------------------------------------- calibration

def fit_calibration(d, log=print):
    t, w, f = d["t_imu"], d["w"], d["f"]
    inside = (t >= d["t_tel"][0]) & (t <= d["t_tel"][-1])
    valid = inside & ~d["saturated"]
    if d["saturated"].any():
        log(f"  {d['saturated'].sum()} saturated IMU samples left out of the fit")

    # 1. Pivot axis: direction of the largest gyro variance, then lag and sign from the encoder rate
    _, enc_rate = encoder_at(d, t)
    if np.std(enc_rate[valid]) < MIN_RATE_STD:
        raise SystemExit("too little motion for the calibration (swing the pendulum during the recording)")
    wv = w[valid] - w[valid].mean(axis=0)
    n0 = np.linalg.eigh(wv.T @ wv)[1][:, -1]
    rate0 = w @ n0
    lags = np.arange(-LAG_RANGE_S, LAG_RANGE_S + LAG_STEP_S / 2, LAG_STEP_S)
    corr = []
    for lag in lags:
        _, r = encoder_at(d, t - lag)
        corr.append(np.corrcoef(rate0[valid], r[valid])[0, 1])
    corr = np.array(corr)
    i = int(np.argmax(np.abs(corr)))
    lag = float(lags[i])
    if i in (0, len(lags) - 1):
        log(f"  warning: lag at the edge of the search range ({lag * 1e3:+.1f} ms)")

    # 2. Gyro: encoder rate = n . omega + c (n carries axis, sign and scale; b_g = -c)
    theta_ref, rate_ref = encoder_at(d, t - lag)
    A = np.column_stack([w[valid], np.ones(valid.sum())])
    sol, *_ = np.linalg.lstsq(A, rate_ref[valid], rcond=None)
    n, b_g = sol[:3], -sol[3]
    rate = w @ n - b_g
    gyro_rms = float(np.sqrt(np.mean((rate[valid] - rate_ref[valid]) ** 2)))

    # 3. Accelerometer, linear in (c, s, Q1, Q2, b_u, b_v), see the module docstring
    n_hat = n / np.linalg.norm(n)
    u, v = plane_basis(n_hat)
    acc = smooth(np.gradient(smooth(rate, 1.0), t), 1.5)  # theta_ddot, offline: zero phase
    fu, fv = f @ u, f @ v
    th, wd, al = theta_ref[valid], rate[valid], acc[valid]
    rows_u = np.column_stack([G * np.cos(th), G * np.sin(th), -wd ** 2, -al, np.ones_like(th), np.zeros_like(th)])
    rows_v = np.column_stack([-G * np.sin(th), G * np.cos(th), al, -wd ** 2, np.zeros_like(th), np.ones_like(th)])
    M = np.vstack([rows_u, rows_v])
    y = np.concatenate([fu[valid], fv[valid]])
    x, *_ = np.linalg.lstsq(M, y, rcond=None)
    c, s, q1, q2, b_u, b_v = x
    acc_rms = float(np.sqrt(np.mean((M @ x - y) ** 2)))
    k = math.hypot(c, s)
    delta = math.atan2(s, c)
    # Q = k R(delta) P  ->  P = R(-delta) Q / k
    p_r = (math.cos(delta) * q1 + math.sin(delta) * q2) / k
    p_t = (-math.sin(delta) * q1 + math.cos(delta) * q2) / k

    span = np.degrees(np.ptp(th))
    cal = {
        "n": n.tolist(), "b_g": float(b_g), "lag_s": lag, "u": u.tolist(), "v": v.tolist(),
        "delta": delta, "k": k, "p_r": p_r, "p_t": p_t, "b_u": float(b_u), "b_v": float(b_v),
        "fit": {"gyro_rms_rad_s": gyro_rms, "acc_rms_m_s2": acc_rms, "lag_corr": float(corr[i]),
                "theta_span_deg": float(span), "theta_ddot_max": float(np.max(np.abs(al))),
                "theta_dot_max": float(np.max(np.abs(wd)))},
    }

    axis_tilt = math.degrees(math.acos(min(1.0, np.max(np.abs(n_hat)))))
    log("calibration (fitted against the encoder):")
    log(f"  pivot axis n = ({n[0]:+.4f}, {n[1]:+.4f}, {n[2]:+.4f}), |n| = {np.linalg.norm(n):.4f}, "
        f"{axis_tilt:.1f} deg off sensor axis {'xyz'[int(np.argmax(np.abs(n_hat)))]}")
    log(f"  gyro bias b_g = {b_g:+.4f} rad/s ({math.degrees(b_g):+.2f} deg/s), "
        f"rate residual {gyro_rms:.3f} rad/s rms")
    log(f"  IMU lag {lag * 1e3:+.1f} ms (correlation {corr[i]:+.4f})")
    log(f"  mounting angle delta = {math.degrees(delta):+.2f} deg, accel scale k = {k:.4f}")
    log(f"  lever arm p_r = {p_r * 1e3:+.1f} mm, p_t = {p_t * 1e3:+.1f} mm, "
        f"offsets b_u = {b_u:+.3f}, b_v = {b_v:+.3f} m/s^2")
    log(f"  accel residual {acc_rms:.3f} m/s^2 rms; excitation: theta span {span:.0f} deg, "
        f"|theta_dot| max {cal['fit']['theta_dot_max']:.1f} rad/s, |theta_ddot| max {cal['fit']['theta_ddot_max']:.0f} rad/s^2")
    if span < 90:
        log("  warning: theta span < 90 deg, mounting angle and offsets are poorly separated (turn it further)")
    if cal["fit"]["theta_ddot_max"] < 10:
        log("  warning: little angular acceleration, the lever arm is poorly determined (let it swing)")
    return cal


# ---------------------------------------------------------------- estimator

def estimate(cal, d, tau=0.5, accel_lpf_hz=15.0):
    """Causal estimates from the IMU only: gyro-only, accel raw, accel compensated, fused."""
    t, f, w = d["t_imu"], d["f"], d["w"]
    n, u, v = (np.array(cal[k]) for k in ("n", "u", "v"))
    rate = w @ n - cal["b_g"]

    # theta_ddot: difference of the rate, first-order low-pass (causal)
    dt = np.diff(t, prepend=t[0] - 0.01)
    dt[dt <= 0] = 1e-3
    raw_acc = np.diff(rate, prepend=rate[0]) / dt
    acc = np.empty_like(raw_acc)
    y = 0.0
    for i, (a, h) in enumerate(zip(raw_acc, dt)):
        alpha = h / (h + 1 / (2 * math.pi * accel_lpf_hz))
        y += alpha * (a - y)
        acc[i] = y

    # Accelerometer in the arm frame: (f_r, f_t) = R(-delta) ((f_u, f_v) - b) / k
    cd, sd, k = math.cos(cal["delta"]), math.sin(cal["delta"]), cal["k"]
    fu, fv = f @ u - cal["b_u"], f @ v - cal["b_v"]
    f_r = (cd * fu + sd * fv) / k
    f_t = (-sd * fu + cd * fv) / k
    p_r, p_t = cal["p_r"], cal["p_t"]
    g_cos = f_r + rate ** 2 * p_r + acc * p_t
    g_sin = acc * p_r - rate ** 2 * p_t - f_t
    theta_acc = np.arctan2(g_sin, g_cos)
    theta_acc_raw = np.arctan2(-f_t, f_r)

    # Complementary filter with bias estimate
    k_p = 1.0 / tau
    k_i = k_p ** 2 / 4
    fused = np.empty_like(theta_acc)
    th, b = theta_acc[0], 0.0
    for i in range(len(t)):
        if i:
            if not d["saturated"][i]:
                e = wrap(theta_acc[i] - th)
                b -= k_i * e * dt[i]
            else:
                e = 0.0
            # trapezoid: at 18 rad/s the pendulum turns 10 deg between two 100 Hz samples
            th += (0.5 * (rate[i] + rate[i - 1]) - b + k_p * e) * dt[i]
        fused[i] = th

    gyro_only = np.concatenate(([0.0], np.cumsum(0.5 * (rate[1:] + rate[:-1]) * dt[1:])))
    return {"rate": rate, "theta_ddot": acc, "accel raw": theta_acc_raw, "accel compensated": theta_acc,
            "fused": fused, "gyro only": gyro_only}


def evaluate(cal, d, est, skip_s=2.0, log=print):
    """Errors against the encoder at the IMU samples' physical times."""
    t = d["t_imu"]
    theta_ref, rate_ref = encoder_at(d, t - cal["lag_s"])
    inside = (t - cal["lag_s"] >= d["t_tel"][0]) & (t - cal["lag_s"] <= d["t_tel"][-1])
    use = inside & (t >= t[inside][0] + skip_s)  # the fused filter starts from the accelerometer, let it settle
    est = dict(est)
    est["gyro only"] = est["gyro only"] - est["gyro only"][inside][0] + theta_ref[inside][0]  # start at the encoder

    segments = {
        "all": use,
        "near upright |theta| < 20 deg": use & (np.abs(wrap(theta_ref)) < math.radians(20)),
        "at rest |theta_dot| < 0.05 rad/s": use & (np.abs(rate_ref) < 0.05),
        "moving |theta_dot| > 1 rad/s": use & (np.abs(rate_ref) > 1.0),
    }
    names = ["gyro only", "accel raw", "accel compensated", "fused"]
    log(f"\nerror against the encoder in deg, rms / max (first {skip_s:.0f} s skipped):")
    log(f"  {'':34s}" + "".join(f"{n:>22s}" for n in names) + "   samples")
    errors = {n: np.degrees(wrap(est[n] - theta_ref)) for n in names}
    for label, mask in segments.items():
        if mask.sum() < 10:
            continue
        cells = "".join(f"{np.sqrt(np.mean(errors[n][mask] ** 2)):>12.2f} / {np.max(np.abs(errors[n][mask])):6.2f}"
                        for n in names)
        log(f"  {label:34s}{cells}   {mask.sum():7d}")
    return theta_ref, rate_ref, errors, use


def cpp_config(cal, tau, accel_lpf_hz, source):
    """The calibration as an ImuThetaConfig initializer for firmware/main (app.cpp)."""
    def vec(key):
        return "{" + ", ".join(f"{x:.6f}f" for x in cal[key]) + "}"
    fit = cal.get("fit", {})
    return "\n".join([
        f"// From {source} (host/scripts/imu_theta.py --cpp): fitted against the encoder,",
        f"// lever arm {cal['p_r'] * 1e3:.1f} mm, IMU lag {cal['lag_s'] * 1e3:.1f} ms"
        + (f", accel residual {fit['acc_rms_m_s2']:.3f} m/s^2" if fit else ""),
        "constexpr ImuThetaConfig IMU_THETA_CONFIG{",
        f"    {vec('n')},  // n",
        f"    {cal['b_g']:.6f}f,  // b_g, rad/s",
        f"    {vec('u')},  // u",
        f"    {vec('v')},  // v",
        f"    {cal['delta']:.6f}f,  // delta, rad",
        f"    {cal['k']:.6f}f,  // k",
        f"    {cal['p_r']:.6f}f,  // p_r, m",
        f"    {cal['p_t']:.6f}f,  // p_t, m",
        f"    {cal['b_u']:.6f}f,  // b_u, m/s^2",
        f"    {cal['b_v']:.6f}f,  // b_v, m/s^2",
        f"    {float(tau)}f,  // tau, s",
        f"    {float(accel_lpf_hz)}f,  // theta_ddot low-pass, Hz",
        "    100000u,  // max gap, us: longer restarts the filter",
        "};",
    ])


def plot(d, est, theta_ref, rate_ref, errors, title):
    import pyqtgraph as pg

    app = pg.mkQApp("IMU theta")
    win = pg.GraphicsLayoutWidget(title=title)
    win.resize(1200, 900)
    t = d["t_imu"]
    colours = {"encoder": "w", "gyro only": (150, 150, 150), "accel raw": (230, 80, 80),
               "accel compensated": (255, 170, 60), "fused": (80, 200, 255)}
    p1 = win.addPlot(row=0, col=0, title="theta [deg]")
    p1.addLegend()
    p1.plot(t, np.degrees(wrap(theta_ref)), pen=pg.mkPen(colours["encoder"], width=2), name="encoder")
    for name in ("accel raw", "accel compensated", "gyro only", "fused"):
        p1.plot(t, np.degrees(wrap(est[name])), pen=pg.mkPen(colours[name], width=1), name=name)
    p2 = win.addPlot(row=1, col=0, title="error against the encoder [deg]")
    p2.addLegend()
    for name, e in errors.items():
        p2.plot(t, e, pen=pg.mkPen(colours[name], width=1), name=name)
    p3 = win.addPlot(row=2, col=0, title="theta_dot [rad/s]")
    p3.addLegend()
    p3.plot(t, rate_ref, pen=pg.mkPen("w", width=2), name="encoder")
    p3.plot(t, est["rate"], pen=pg.mkPen(colours["fused"], width=1), name="gyro")
    p3.setLabel("bottom", "time", "s")
    for p in (p1, p2, p3):
        p.showGrid(x=True, y=True, alpha=0.3)
        for side in ("left", "bottom"):
            p.getAxis(side).enableAutoSIPrefix(False)
        if p is not p1:
            p.setXLink(p1)
    win.show()
    app.exec()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("telemetry_csv", help="pendulum-telemetry --csv")
    ap.add_argument("imu_csv", help="pendulum-telemetry --imu-csv (same recording)")
    ap.add_argument("--calib", help="use this calibration (JSON) instead of fitting one on this recording")
    ap.add_argument("--save", help="write the fitted calibration to this JSON file")
    ap.add_argument("--tau", type=float, default=0.5, help="complementary filter time constant in s (default 0.5)")
    ap.add_argument("--accel-lpf", type=float, default=15.0, metavar="HZ",
                    help="low-pass of the theta_ddot estimate in Hz (default 15)")
    ap.add_argument("--skip", type=float, default=2.0, metavar="SECONDS", help="settling time left out of the errors")
    ap.add_argument("--plot", action="store_true", help="show encoder, estimates and errors (pyqtgraph)")
    ap.add_argument("--cpp", action="store_true",
                    help="print the calibration and filter settings as ImuThetaConfig for the firmware")
    args = ap.parse_args()

    d = load(args.telemetry_csv, args.imu_csv)
    print(f"{len(d['t_tel'])} telemetry and {len(d['t_imu'])} IMU samples, "
          f"{d['t_tel'][-1] - d['t_tel'][0]:.1f} s; encoder angle from {d['source']}")
    if args.calib:
        cal = json.loads(Path(args.calib).read_text())
        print(f"calibration from {args.calib}")
    else:
        cal = fit_calibration(d)
        if args.save:
            Path(args.save).write_text(json.dumps(cal, indent=2))
            print(f"  saved to {args.save}")

    if args.cpp:
        print("\n" + cpp_config(cal, args.tau, args.accel_lpf, args.calib or args.save or args.imu_csv) + "\n")

    est = estimate(cal, d, args.tau, args.accel_lpf)
    theta_ref, rate_ref, errors, _ = evaluate(cal, d, est, args.skip)
    print(f"\nfused: tau = {args.tau} s, theta_ddot low-pass {args.accel_lpf} Hz; "
          f"the IMU lags the encoder by {cal['lag_s'] * 1e3:+.1f} ms on top")
    if args.plot:
        plot(d, est, theta_ref, rate_ref, errors, f"{args.telemetry_csv} / {args.imu_csv}")


if __name__ == "__main__":
    main()
