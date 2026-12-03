import math

import numpy as np

from pendulum_simulation import Bryson, Params, SimConfig, design, discretize, linear_model, lqr, simulate

P = Params()


def test_open_loop_poles():
    A, _ = linear_model(P)
    poles = np.sort(np.linalg.eigvals(A).real)
    a = math.sqrt(P.mgl / P.I_p)
    assert np.allclose(poles, [-a, 0.0, 0.0, a], atol=1e-6)


def test_discretize_small_step():
    A, B = linear_model(P)
    T = 1e-6
    Ad, Bd = discretize(A, B, T)
    assert np.allclose(Ad, np.eye(4) + A * T, atol=1e-9)
    assert np.allclose(Bd, B * T, rtol=1e-3)


def test_discrete_closed_loop_stable():
    for rate in (40.0, 200.0, 1000.0):
        d = design(P, rate)
        assert np.all(np.abs(np.linalg.eigvals(d.Ad - d.Bd @ d.K)) < 1.0)


def test_discrete_approaches_continuous():
    A, B = linear_model(P)
    w = Bryson()
    K_c = lqr(A, B, w.Q(), w.R())
    K_d = design(P, 20000.0, w).K
    assert np.allclose(K_d, K_c, rtol=0.01)


def test_gain_signs():
    # theta > 0: gravity tips the pendulum further, the pendulum feels -tau -> tau must be > 0
    k1 = design(P, 1000.0).K[0, 0]
    assert k1 < 0


def test_simulation_balances():
    d = design(P, 1000.0)
    r = simulate(P, d.K, SimConfig(duration_s=3.0))
    assert not r.fell
    assert abs(math.degrees(r.x[-1, 0])) < 0.5


def test_held_start_saturates_and_is_released():
    # A hand holding the pendulum after engaging takes the reaction torque: the wheel runs
    # into its speed limit (back-EMF = v_max) and the controller stays saturated
    d = design(P, 1000.0)
    stuck = simulate(P, d.K, SimConfig(theta0_deg=3.0, hold_s=0.3, duration_s=2.0, phi_limit=None, sat_release_s=None))
    v_max = 6.0
    assert np.max(np.abs(stuck.x[:, 3])) > 0.9 * (v_max - P.u_0) / P.k_e
    assert stuck.released_at is None
    released = simulate(P, d.K, SimConfig(theta0_deg=3.0, hold_s=0.3, duration_s=2.0))
    assert released.released_at is not None and released.released_at < 1.0
    # A short hold near upright is tolerated
    short = simulate(P, d.K, SimConfig(theta0_deg=1.0, hold_s=0.1, duration_s=3.0))
    assert not short.fell and short.released_at is None


def test_encoder_offset_shifts_wheel_angle():
    # Steady state with theta_b: tau = 0 -> true angle 0, and K x_hat = 0 with
    # x_hat = (theta_b, 0, phi, 0) -> phi = -k1 / k3 * theta_b
    d = design(P, 1000.0)
    r = simulate(P, d.K, SimConfig(theta0_deg=0.0, theta_b_deg=1.0, duration_s=12.0))
    k1, _, k3, _ = d.K[0]
    expected = -k1 / k3 * math.radians(1.0)
    assert not r.fell
    assert abs(r.x[-1, 2] - expected) < 0.1 * abs(expected)
