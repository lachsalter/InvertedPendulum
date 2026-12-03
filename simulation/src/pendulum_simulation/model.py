"""Linearised model around the upright position, torque as input (control.md).

State x = (theta, theta_dot, phi, phi_dot):
    theta  pendulum angle from the balance point, rad
    phi    wheel angle relative to the pendulum, rad
Input tau: motor torque on the wheel, N m; the pendulum feels -tau.

    I_p theta_ddot = mgl theta - tau
    I_w (theta_ddot + phi_ddot) = tau
"""
import numpy as np
from scipy.linalg import expm

from .params import Params

STATE_NAMES = ("theta", "theta_dot", "phi", "phi_dot")
STATE_UNITS = ("rad", "rad/s", "rad", "rad/s")


def linear_model(p: Params) -> tuple[np.ndarray, np.ndarray]:
    """Continuous-time A (4x4) and B (4x1)."""
    a = p.mgl / p.I_p
    A = np.array([
        [0.0, 1.0, 0.0, 0.0],
        [a,   0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [-a,  0.0, 0.0, 0.0],
    ])
    B = np.array([[0.0], [-1.0 / p.I_p], [0.0], [1.0 / p.I_w + 1.0 / p.I_p]])
    return A, B


def discretize(A: np.ndarray, B: np.ndarray, T: float) -> tuple[np.ndarray, np.ndarray]:
    """Zero-order hold: the input stays constant over one sample period T."""
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n] = A
    M[:n, n:] = B
    E = expm(M * T)
    return E[:n, :n], E[:n, n:]
