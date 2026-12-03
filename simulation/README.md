# pendulum-simulation

Model, LQR design and simulation of the reaction wheel pendulum. Separate from `host/` (telemetry tools), no hardware needed. Model: [`control.md`](../control.md), parameters: [`measurements/README.md`](../measurements/README.md).

Managed with [uv](https://docs.astral.sh/uv/). Run all commands from this folder.

```
uv run pendulum-lqr                      # gains K at 1 kHz, simulation, plot
uv run pendulum-lqr --rate 200           # design and simulate for another loop rate
uv run pendulum-lqr --no-sim             # only the gains
uv run pendulum-lqr --theta0 10 --v-max 3 --save out.png
uv run pendulum-lqr --hold 0.3           # a hand holds the pendulum 0.3 s after engaging
uv run pendulum-lqr --w-phi 5            # Bryson weights, see --help
uv run pytest
```

## What it computes

- **Model:** linearised around the upright position, torque τ on the wheel as input, state x = (θ, θ̇, φ, φ̇). θ from the balance point, φ the wheel angle relative to the pendulum.
- **Design:** discrete LQR (zero-order hold at the loop rate), τ = −K x, weights from Bryson's rule: each state and the torque divided by its largest acceptable deviation (defaults: 3°, 0.5 rad/s, 15 rad, 20 rad/s, 0.1 N·m).
- **Simulation:** the nonlinear pendulum with what the design leaves out: sin θ, the voltage-mode motor (back-EMF, 0.12 V offset, limit 6 V like the firmware), pivot friction, encoder quantization, velocities from count differences, the link delay, an encoder offset θ_b, and optionally a hand holding the pendulum at the start (`--hold`). Not modelled: cogging, winding inductance, static friction of the pivot.

The controller in the simulation is the firmware's law (`firmware/main/Core/Src/balance_controller.cpp`):

```
tau = -(k1 θ + k2 θ̇ + k3 φ + k4 φ̇)
v   = tau / c + k_e φ̇ + 0.12 V sign(φ̇)      c = k_t/R = 0.033 N m/V,  k_e = 0.138 V/(rad/s)
u_q = -v, limited to ±v_max                 positive u_q turns the wheel negative
```

with its safeguards: φ limited to ±10 rad (the reference follows the wheel beyond that), and release after 0.5 s of continuous saturation (`--no-safeguards` turns both off).

## Layout

- `src/pendulum_simulation/params.py`: measured parameters.
- `src/pendulum_simulation/model.py`: A, B and the zero-order-hold discretization.
- `src/pendulum_simulation/lqr.py`: Bryson weights, continuous and discrete LQR.
- `src/pendulum_simulation/sim.py`: nonlinear simulation with the sampled controller (RK4, 0.1 ms).
- `src/pendulum_simulation/cli.py`: the `pendulum-lqr` command.
- `tests/`: model, LQR and simulation checks.

## First results (default weights)

K at 1 kHz: k1 = −2.74 N·m/rad, k2 = −0.286 N·m/(rad/s), k3 = −0.0063 N·m/rad, k4 = −0.0083 N·m/(rad/s). Closed-loop poles at −94, −9.6 and −1.4 ± 0.6j rad/s. Simulation defaults: 1 kHz, 1 ms delay, 20 ms velocity window, 6 V, safeguards on, free start (no hand).

| Case | Result |
|---|---|
| 3° start | balances, peak 4.4 V, wheel up to 6.6 rad/s |
| loop rate 500 / 200 / 100 / 40 Hz | all balance (40 Hz: final error 0.2°) |
| voltage limit 3 V (the ESC's limit in the first tests) | balances from 8° (2 % of the time saturated) |
| start angle up to 15° | balances, wheel up to 30 rad/s |
| without the back-EMF / offset feed-forward | balances, but 3 rad/s residual wheel speed |
| θ_b = 1° | balances; the wheel settles at φ = −k1/k3 · θ_b ≈ −7.6 rad instead of spinning |
| delay 5 ms | balances |

## Velocity window

θ̇ and φ̇ are count differences over a window W: a moving average of the velocity. One count in the window is 0.77 mrad / W, which k2 turns into a voltage step of k2 · 0.77 mrad / (W · c). The estimate lags by W / 2; what counts is the lag around the pendulum's unstable pole (~10 rad/s), not at the fast closed-loop pole. θ and φ themselves are not delayed.

Simulated at 1 kHz, 3° start, the last 2 s of 4 s:

| Window | Resolution | Voltage chatter (rms) | Overshoot of the 3° response |
|---|---|---|---|
| 1 ms | 0.77 rad/s | 2.6 V | 0.63° |
| 5 ms | 0.15 rad/s | 0.76 V | 0.66° |
| 20 ms | 0.04 rad/s | 0.21 V | 0.67° |
| 40 ms | 0.02 rad/s | 0.11 V | 0.58° |
| 80 ms | 0.01 rad/s | 0.06 V | 1.31° |

Up to ~40 ms the lag costs nothing visible; beyond that the overshoot grows. Chosen: **20 ms**, margin for cogging and disturbances that the simulation does not have. A gentler design (`--w-theta-dot 2`: smaller k2, fast pole 30 instead of 94 rad/s) cuts the chatter by another 25–35 %. If the window is not enough: an observer (Kalman filter), which uses the model and the commanded torque and lags less for the same smoothing.

## Held start

In the first hardware tests (3 V limit, capture at 10°) the controller engaged while a hand still held the pendulum. The hand takes the reaction torque, so only the wheel accelerates: within about 0.1 s it reaches the speed where the back-EMF cancels the whole voltage, (v_max − 0.12 V) / k_e ≈ 21 rad/s at 3 V. There the motor has no torque left, u_q stays at the limit, and φ winds up. To slow the wheel, the controller would first have to lean the pendulum, which needs torque it no longer has. `--hold` reproduces this; without the safeguards the controller stays saturated until the pendulum falls.

How long a hand may hold the pendulum after engaging (longer: saturated, falls; with the safeguards released after 0.5 s):

| Angle at engagement | 3 V | 6 V |
|---|---|---|
| 1° | ~150 ms | > 200 ms |
| 3° | ~50 ms | ~100 ms |

Consequences in the firmware: voltage limit 6 V, capture at 3° (little torque demand while the hand lets go), engage only with the wheel slower than 5 rad/s, φ limit and the saturation release. Free starts are unaffected: up to 15° at 6 V without a release.
