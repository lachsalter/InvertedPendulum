"""Nonlinear simulation of the pendulum under the sampled LQR controller.

What the LQR design does not know about and the simulation adds:
- sin(theta) instead of theta,
- the voltage-mode motor: tau = c (v - u_0 sign(phi_dot) - k_e phi_dot), limited to +-v_max,
- dry friction in the pendulum bearing,
- encoder quantization and velocities from count differences,
- the delay from sampling to the voltage at the motor (F4 -> ESC link),
- an offset theta_b between the encoder zero and the true balance point,
- optionally a hand holding the pendulum at the start (hold_s): the hand takes the
  reaction torque, only the wheel moves.

Not modelled: cogging (dead band up to ~0.35 V with the wheel at rest), winding
inductance, sensor noise beyond quantization, static friction of the pivot.

The controller is the firmware's law with torque as input (balance_controller.cpp):
    tau_cmd = -K x_hat
    v = tau_cmd / c + k_e phi_dot_hat + u_0 sign(phi_dot_hat)    (feed-forward)
with the firmware's safeguards:
    phi_limit       the phi reference follows the wheel beyond +-phi_limit (no wind-up)
    sat_release_s   saturated that long without a break -> released (0 V, controller off)
Everything here is in the model's sign convention (tau and v turn the wheel towards
positive phi). On the ESC, positive u_q turns the wheel negative: u_q = -v.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .params import Params

FALLEN_RAD = 0.5        # |theta| beyond this counts as fallen, simulation stops
SIGN_WIDTH = 0.05       # rad/s, smoothing of the plant's sign(phi_dot) and friction
FF_SIGN_WIDTH = 0.5     # rad/s, the controller's u_0 feed-forward ramps in over this


@dataclass(frozen=True)
class SimConfig:
    rate_hz: float = 1000.0         # controller rate
    duration_s: float = 5.0
    theta0_deg: float = 3.0         # initial angle from the true balance point
    theta_b_deg: float = 0.0        # true balance point in encoder coordinates
    hold_s: float = 0.0             # pendulum held at theta0 for this long, then released
    delay_s: float = 0.001          # sampling -> voltage applied at the motor
    vel_window_s: float = 0.020     # velocity = count difference over this window (see README)
    v_max: float | None = 6.0       # voltage limit of the firmware; None: V_bus / sqrt(3)
    feedforward: bool = True        # back-EMF and u_0 compensation
    phi_limit: float | None = 10.0  # rad, None: no limit
    sat_release_s: float | None = 0.5   # s, None: never release
    dt: float = 1e-4                # integration step (RK4)


@dataclass
class SimResult:
    t: np.ndarray
    x: np.ndarray           # true state (theta from balance, theta_dot, phi, phi_dot), N x 4
    x_hat: np.ndarray       # controller's state estimate (encoder coordinates, phi from its reference), N x 4
    v: np.ndarray           # voltage at the motor
    tau: np.ndarray         # motor torque on the wheel
    v_max: float
    fell: bool
    released_at: float | None   # time of a saturation release, None if none

    def summary(self) -> dict:
        end = self.t > self.t[-1] - 0.5
        return {
            "fell": self.fell,
            "released at (s)": self.released_at,
            "max |v| (V)": float(np.max(np.abs(self.v))),
            "saturated (% of time)": float(100.0 * np.mean(np.abs(self.v) >= self.v_max - 1e-9)),
            "max |theta| (deg)": float(np.degrees(np.max(np.abs(self.x[:, 0])))),
            "max |phi_dot| (rad/s)": float(np.max(np.abs(self.x[:, 3]))),
            "final |theta| (deg)": float(np.degrees(np.max(np.abs(self.x[end, 0])))),
            "final |phi_dot| (rad/s)": float(np.max(np.abs(self.x[end, 3]))),
            "final phi (rad)": float(self.x[-1, 2]),
        }


def _derivative(p: Params, s: np.ndarray, v: float, held: bool) -> tuple[np.ndarray, float]:
    theta, theta_dot, _, phi_dot = s
    tau = p.c * (v - p.u_0 * math.tanh(phi_dot / SIGN_WIDTH) - p.k_e * phi_dot)
    if held:
        # The hand keeps the pendulum still and takes the reaction torque
        return np.array([0.0, 0.0, phi_dot, tau / p.I_w]), tau
    friction = p.pivot_friction * math.tanh(theta_dot / SIGN_WIDTH)
    theta_ddot = (p.mgl * math.sin(theta) - tau - friction) / p.I_p
    phi_ddot = tau / p.I_w - theta_ddot
    return np.array([theta_dot, theta_ddot, phi_dot, phi_ddot]), tau


def _rk4(p: Params, s: np.ndarray, v: float, dt: float, held: bool) -> np.ndarray:
    k1, _ = _derivative(p, s, v, held)
    k2, _ = _derivative(p, s + 0.5 * dt * k1, v, held)
    k3, _ = _derivative(p, s + 0.5 * dt * k2, v, held)
    k4, _ = _derivative(p, s + dt * k3, v, held)
    return s + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)


def simulate(p: Params, K: np.ndarray, cfg: SimConfig = SimConfig()) -> SimResult:
    K = np.asarray(K).reshape(4)
    T = 1.0 / cfg.rate_hz
    steps_per_sample = max(1, round(T / cfg.dt))
    delay_steps = round(cfg.delay_s / cfg.dt)
    window = max(1, round(cfg.vel_window_s * cfg.rate_hz))
    v_max = p.v_max if cfg.v_max is None else cfg.v_max
    count = 2.0 * math.pi / p.counts_per_rev
    theta_b = math.radians(cfg.theta_b_deg)
    sat_release_samples = None if cfg.sat_release_s is None else round(cfg.sat_release_s * cfg.rate_hz)

    def quantize(angle: float) -> float:
        return math.floor(angle / count) * count

    s = np.array([math.radians(cfg.theta0_deg), 0.0, 0.0, 0.0])
    history = deque([(quantize(s[0] + theta_b), quantize(s[2]))] * (window + 1), maxlen=window + 1)
    pending: deque[tuple[int, float]] = deque()
    v_applied = 0.0
    x_hat = np.zeros(4)
    phi_ref = 0.0
    saturated_samples = 0
    released_at = None

    n = round(cfg.duration_s / cfg.dt)
    hold_steps = round(cfg.hold_s / cfg.dt)
    t_log, x_log, xh_log, v_log, tau_log = [], [], [], [], []
    fell = False
    for i in range(n):
        held = i < hold_steps
        if i % steps_per_sample == 0:
            history.append((quantize(s[0] + theta_b), quantize(s[2])))
            (th_old, ph_old), (th, ph) = history[0], history[-1]
            if cfg.phi_limit is not None:
                phi_ref = min(max(phi_ref, ph - cfg.phi_limit), ph + cfg.phi_limit)
            x_hat = np.array([th, (th - th_old) / (window * T), ph - phi_ref, (ph - ph_old) / (window * T)])
            v = 0.0
            if released_at is None:
                tau_cmd = -K @ x_hat
                v = tau_cmd / p.c
                if cfg.feedforward:
                    v += p.k_e * x_hat[3] + p.u_0 * max(-1.0, min(1.0, x_hat[3] / FF_SIGN_WIDTH))
                saturated_samples = saturated_samples + 1 if abs(v) > v_max else 0
                v = max(-v_max, min(v_max, v))
                if sat_release_samples is not None and saturated_samples > sat_release_samples:
                    released_at = i * cfg.dt
                    v = 0.0
            pending.append((i + delay_steps, v))
        while pending and pending[0][0] <= i:
            v_applied = pending.popleft()[1]

        _, tau = _derivative(p, s, v_applied, held)
        t_log.append(i * cfg.dt)
        x_log.append(s.copy())
        xh_log.append(x_hat)
        v_log.append(v_applied)
        tau_log.append(tau)

        s = _rk4(p, s, v_applied, cfg.dt, held)
        if abs(s[0]) > FALLEN_RAD:
            fell = True
            break

    return SimResult(np.array(t_log), np.array(x_log), np.array(xh_log),
                     np.array(v_log), np.array(tau_log), v_max, fell, released_at)
