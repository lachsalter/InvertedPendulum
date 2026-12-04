"""scripts/imu_theta.py on a simulated recording with known geometry, lag, bias and noise."""
import csv
import importlib.util
import math
from pathlib import Path

import numpy as np

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "imu_theta.py"
spec = importlib.util.spec_from_file_location("imu_theta", SCRIPT)
imu_theta = importlib.util.module_from_spec(spec)
spec.loader.exec_module(imu_theta)

G = imu_theta.G
A = 88.6           # mgl / J of the real pendulum, 1/s^2
P_R, P_T = 0.105, 0.008
LAG = 0.004        # IMU sample taken 4 ms before its stamp
GYRO_BIAS = np.array([0.02, -0.03, 0.01])   # rad/s
ACC_BIAS = np.array([0.3, -0.2, 0.15])      # m/s^2
ACC_FS, GYR_FS = 8, 2000


def trajectory(dt=0.0005):
    """theta from upright: hanging, turned slowly by hand 1.5 turns to near upright, let go there."""
    t, th, w = [], [], []
    time = 0.0
    for _ in range(int(3 / dt)):                     # 3 s hanging
        t.append(time); th.append(math.pi); w.append(0.0); time += dt
    T, turn = 10.0, 3 * math.pi - 0.3
    for i in range(int(T / dt)):                     # slow turn, 10 s, ends at rest 0.3 rad before upright
        x = i * dt / T
        t.append(time); th.append(math.pi + turn * (3 * x * x - 2 * x ** 3))
        w.append(turn * (6 * x - 6 * x * x) / T); time += dt
    theta, omega = math.pi + turn, 0.0               # released: falls back
    for _ in range(int(12 / dt)):
        alpha = A * math.sin(theta) - 0.4 * omega
        omega += alpha * dt
        theta += omega * dt
        t.append(time); th.append(theta); w.append(omega); time += dt
    t, th, w = map(np.array, (t, th, w))
    return t, th, w, np.gradient(w, t)


def write_recording(tmp_path, seed=1):
    rng = np.random.default_rng(seed)
    t, th, w, al = trajectory()
    # Sensor frame: arm axes r, t and the pivot axis n, rotated arbitrarily (r x t = n)
    q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    if np.linalg.det(q) < 0:
        q[:, 2] *= -1
    e_r, e_t, n = q[:, 0], q[:, 1], q[:, 2]

    t0_us = 0xFFFFFFFF - 3_000_000  # the timestamps wrap during the recording
    tel_path, imu_path = tmp_path / "tel.csv", tmp_path / "imu.csv"
    with open(tel_path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t_us", "pend_counts", "fly_counts", "pend_ppr", "fly_ppr", "theta", "theta_dot", "phi",
                     "phi_dot", "tau", "u_q", "mode", "flags"])
        for ts in np.arange(0.0, t[-1], 0.01):
            x = np.interp(ts, t, th)
            counts = round(x / (2 * math.pi) * 8192)
            wrapped = math.remainder(counts * 2 * math.pi / 8192, 2 * math.pi)
            wr.writerow([(t0_us + int(ts * 1e6)) % (1 << 32), counts, 0, 2048, 2048, f"{wrapped:.7f}",
                         0, 0, 0, 0, 0, 0, 0x04])
    with open(imu_path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t_us", "acc_x", "acc_y", "acc_z", "gyr_x", "gyr_y", "gyr_z", "temperature", "sensor_time",
                     "gyr_fs_dps", "acc_fs_g", "read_errors"])
        for ts in np.arange(0.0035, t[-1] - 0.01, 0.01):
            tp = ts - LAG
            x, wd, a = (np.interp(tp, t, y) for y in (th, w, al))
            f_r = G * math.cos(x) - wd ** 2 * P_R - a * P_T
            f_t = -G * math.sin(x) - wd ** 2 * P_T + a * P_R
            fs = f_r * e_r + f_t * e_t + ACC_BIAS + rng.normal(0, 0.02, 3)
            ws = wd * n + GYRO_BIAS + rng.normal(0, 0.003, 3)
            acc_raw = np.clip(np.round(fs / (ACC_FS * G) * 32768), -32768, 32767).astype(int)
            gyr_raw = np.clip(np.round(ws / math.radians(GYR_FS) * 32800), -32768, 32767).astype(int)
            wr.writerow([(t0_us + int(ts * 1e6)) % (1 << 32), *acc_raw, *gyr_raw, 2560, 0, GYR_FS, ACC_FS, 0])
    return tel_path, imu_path


def test_fit_recovers_geometry_and_fused_theta_tracks_the_encoder(tmp_path):
    tel, imu = write_recording(tmp_path)
    d = imu_theta.load(tel, imu)
    assert not d["saturated"].any()
    cal = imu_theta.fit_calibration(d, log=lambda *_: None)

    assert abs(cal["lag_s"] - LAG) <= 0.001
    assert abs(np.linalg.norm(cal["n"]) - 1) < 0.01
    assert abs(cal["p_r"] - P_R) < 0.003 and abs(cal["p_t"] - P_T) < 0.003
    assert abs(cal["k"] - 1) < 0.01

    est = imu_theta.estimate(cal, d, tau=0.5)
    _, rate_ref, errors, use = imu_theta.evaluate(cal, d, est, log=lambda *_: None)
    rms = {name: float(np.sqrt(np.mean(e[use] ** 2))) for name, e in errors.items()}
    moving = use & (np.abs(rate_ref) > 1.0)
    raw_moving = float(np.sqrt(np.mean(errors["accel raw"][moving] ** 2)))
    comp_moving = float(np.sqrt(np.mean(errors["accel compensated"][moving] ** 2)))

    assert rms["fused"] < 1.0                 # deg, with swings up to 18 rad/s (about 0.6 here)
    assert comp_moving < 0.2 * raw_moving     # the compensation removes most of the dynamic error
