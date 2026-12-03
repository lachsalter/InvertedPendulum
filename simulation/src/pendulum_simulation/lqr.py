"""LQR design with weights from Bryson's rule."""
import math
from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_continuous_are, solve_discrete_are

from .model import discretize, linear_model
from .params import Params


@dataclass(frozen=True)
class Bryson:
    """Largest acceptable deviation of each state and of the torque.

    Bryson's rule: Q = diag(1 / x_max^2), R = 1 / tau_max^2. Each term of the cost
    is then 1 when that quantity reaches its limit.
    """
    theta: float = math.radians(3.0)   # rad
    theta_dot: float = 0.5             # rad/s
    phi: float = 15.0                  # rad, a few wheel turns
    phi_dot: float = 20.0              # rad/s
    tau: float = 0.1                   # N m (0.22 N m at standstill with 12 V)

    def Q(self) -> np.ndarray:
        return np.diag(1.0 / np.array([self.theta, self.theta_dot, self.phi, self.phi_dot]) ** 2)

    def R(self) -> np.ndarray:
        return np.array([[1.0 / self.tau ** 2]])


def lqr(A, B, Q, R) -> np.ndarray:
    """Continuous-time LQR gain, u = -K x."""
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def dlqr(Ad, Bd, Q, R) -> np.ndarray:
    """Discrete-time LQR gain, u[k] = -K x[k]."""
    P = solve_discrete_are(Ad, Bd, Q, R)
    return np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)


@dataclass(frozen=True)
class Design:
    rate_hz: float
    K: np.ndarray          # 1x4, tau = -K x
    Ad: np.ndarray
    Bd: np.ndarray

    @property
    def closed_loop_poles(self) -> np.ndarray:
        """Discrete closed-loop poles mapped to continuous time, s = ln(z) / T (rad/s)."""
        z = np.linalg.eigvals(self.Ad - self.Bd @ self.K)
        return np.log(z.astype(complex)) * self.rate_hz


def design(p: Params, rate_hz: float, weights: Bryson = Bryson()) -> Design:
    """Discrete LQR for a controller running at rate_hz (zero-order hold on the torque)."""
    A, B = linear_model(p)
    Ad, Bd = discretize(A, B, 1.0 / rate_hz)
    K = dlqr(Ad, Bd, weights.Q(), weights.R())
    return Design(rate_hz, K, Ad, Bd)
