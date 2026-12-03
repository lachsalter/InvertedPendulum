"""pendulum-lqr: compute the LQR gains from the measured parameters and simulate them."""
import argparse
import math
from dataclasses import replace

import numpy as np

from .lqr import Bryson, design
from .model import STATE_NAMES, STATE_UNITS, linear_model
from .params import Params
from .sim import SimConfig, simulate


def _print_design(p: Params, weights: Bryson, rate_hz: float):
    A, B = linear_model(p)
    d = design(p, rate_hz, weights)
    np.set_printoptions(precision=4, suppress=True)
    print("Model (torque input), x = (theta, theta_dot, phi, phi_dot):")
    print(f"A =\n{A}\nB = {B.ravel()}")
    print(f"open-loop poles: {np.sort_complex(np.linalg.eigvals(A))} rad/s")
    print()
    print("Bryson weights (largest acceptable deviation):")
    print(f"  theta {math.degrees(weights.theta):g} deg, theta_dot {weights.theta_dot:g} rad/s, "
          f"phi {weights.phi:g} rad, phi_dot {weights.phi_dot:g} rad/s, tau {weights.tau:g} N m")
    print()
    print(f"Discrete LQR at {rate_hz:g} Hz, tau = -K x:")
    for i, (name, unit) in enumerate(zip(STATE_NAMES, STATE_UNITS)):
        unit = unit if "/" not in unit else f"({unit})"
        print(f"  k{i + 1} = {d.K[0, i]:+.5g} N m/{unit:<9} ({name})")
    print("closed-loop poles (continuous equivalent):")
    for s in sorted(d.closed_loop_poles, key=lambda s: (abs(s), s.imag)):
        if s.imag < -1e-9:
            continue
        wn = abs(s)
        zeta = -s.real / wn if wn > 0 else 1.0
        kind = f"{s.real:.2f} +- {s.imag:.2f}j" if s.imag > 1e-9 else f"{s.real:.2f}"
        print(f"  {kind:>18} rad/s   |s| = {wn:6.2f} rad/s ({wn / (2 * math.pi):5.2f} Hz), zeta = {zeta:.2f}")
    print("send to the F4 (from host/, or paste into the GUI):")
    print("  uv run pendulum-telemetry <port> --gains " + " ".join(f"{k:.5g}" for k in d.K.ravel()))
    return d


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rate", type=float, default=1000.0, help="controller rate in Hz (default 1000)")
    w = ap.add_argument_group("Bryson weights (largest acceptable deviation)")
    w.add_argument("--w-theta-deg", type=float, default=3.0)
    w.add_argument("--w-theta-dot", type=float, default=0.5, help="rad/s")
    w.add_argument("--w-phi", type=float, default=15.0, help="rad")
    w.add_argument("--w-phi-dot", type=float, default=20.0, help="rad/s")
    w.add_argument("--w-tau", type=float, default=0.1, help="N m")
    s = ap.add_argument_group("simulation")
    s.add_argument("--theta0", type=float, default=3.0, help="initial angle in deg (default 3)")
    s.add_argument("--theta-b", type=float, default=0.0, help="balance point in encoder coordinates, deg")
    s.add_argument("--duration", type=float, default=5.0, help="s (default 5)")
    s.add_argument("--delay-ms", type=float, default=1.0, help="sampling to voltage at the motor (default 1)")
    s.add_argument("--vel-window-ms", type=float, default=20.0, help="velocity estimation window (default 20)")
    s.add_argument("--v-max", type=float, default=6.0, help="voltage limit in V (default 6, the firmware's)")
    s.add_argument("--hold", type=float, default=0.0, metavar="S",
                   help="a hand holds the pendulum at theta0 for S seconds after engaging (default 0)")
    s.add_argument("--no-feedforward", action="store_true", help="no back-EMF / u_0 compensation")
    s.add_argument("--no-safeguards", action="store_true", help="no phi limit, no release after saturation")
    s.add_argument("--no-sim", action="store_true", help="only print the design")
    s.add_argument("--no-plot", action="store_true", help="simulate, print the summary, no plot")
    s.add_argument("--save", metavar="PNG", help="save the plot instead of showing it")
    args = ap.parse_args(argv)

    p = Params()
    weights = Bryson(math.radians(args.w_theta_deg), args.w_theta_dot, args.w_phi, args.w_phi_dot, args.w_tau)
    d = _print_design(p, weights, args.rate)
    if args.no_sim:
        return

    cfg = SimConfig(rate_hz=args.rate, duration_s=args.duration, theta0_deg=args.theta0,
                    theta_b_deg=args.theta_b, delay_s=args.delay_ms * 1e-3,
                    vel_window_s=args.vel_window_ms * 1e-3, v_max=args.v_max, hold_s=args.hold,
                    feedforward=not args.no_feedforward)
    if args.no_safeguards:
        cfg = replace(cfg, phi_limit=None, sat_release_s=None)
    r = simulate(p, d.K, cfg)
    print()
    print(f"Simulation (nonlinear, voltage mode, v_max {r.v_max:.2f} V, delay {args.delay_ms:g} ms, "
          f"velocity window {args.vel_window_ms:g} ms, theta0 {args.theta0:g} deg, theta_b {args.theta_b:g} deg, "
          f"hold {args.hold:g} s, safeguards {'off' if args.no_safeguards else 'on'}):")
    for key, value in r.summary().items():
        print(f"  {key:<26} {value:.3f}" if isinstance(value, float) else f"  {key:<26} {value}")

    if not args.no_plot:
        _plot(r, args.rate, args.save)


def _plot(r, rate_hz: float, save: str | None):
    import matplotlib
    if save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(9, 9))
    ax[0].plot(r.t, np.degrees(r.x[:, 0]), label="true (from balance point)")
    ax[0].plot(r.t, np.degrees(r.x_hat[:, 0]), lw=0.8, label="encoder")
    ax[0].set_ylabel("theta (deg)")
    ax[1].plot(r.t, r.x[:, 3], label="true")
    ax[1].plot(r.t, r.x_hat[:, 3], lw=0.8, label="estimate")
    ax[1].set_ylabel("phi_dot (rad/s)")
    ax[2].plot(r.t, r.x[:, 2])
    ax[2].set_ylabel("phi (rad)")
    ax[3].plot(r.t, r.v)
    for lim in (-r.v_max, r.v_max):
        ax[3].axhline(lim, color="gray", ls="--", lw=0.8)
    ax[3].set_ylabel("v (V)")
    ax[3].set_xlabel("t (s)")
    for a in ax:
        a.grid(True, alpha=0.3)
    ax[0].legend(loc="upper right")
    ax[1].legend(loc="upper right")
    fig.suptitle(f"LQR at {rate_hz:g} Hz" + ("  (fell)" if r.fell else ""))
    fig.tight_layout()
    if save:
        fig.savefig(save, dpi=120)
        print(f"plot saved to {save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
