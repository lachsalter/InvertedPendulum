# Reaction-wheel pendulum: motor torque, flywheel inertia and catching angle

## 1. Instantaneous torque limitation

Taking the true upright equilibrium as $\theta=0$, the equations of motion are

$$
\begin{aligned}
I_p\ddot\theta &= mgl\sin\theta-\tau,\\
I_w(\ddot\theta+\ddot\varphi)&=\tau.
\end{aligned}
$$

Here $I_p$ includes the orbital inertia of the wheel mass, but excludes its spin inertia $I_w$. The wheel angle $\varphi$ is measured relative to the pendulum.

Setting $\ddot\theta=0$ gives

$$
\boxed{\theta_{\mathrm{crit}}=\arcsin\left(\frac{\tau}{mgl}\right)}.
$$

For $0\leq\tau\leq mgl$, this is the instantaneous braking boundary in the first 90 degrees. If $\tau>mgl$, the motor can overcome gravity throughout that range.

Neither $I_w$ nor $I_p$ appears explicitly: at a given motor torque, the moments either balance or they do not. However, zero angular acceleration does not stop a falling pendulum. For that, negative angular acceleration must be sustained long enough to bring its angular velocity to zero.

## 2. Why wheel inertia matters: torque sustainability

Neglecting friction initially, the voltage-mode motor model is

$$
\tau=\frac{k_t}{R}(U-k_e\dot\varphi).
$$

The relative wheel acceleration is

$$
\ddot\varphi=\frac{\tau}{I_w}-\ddot\theta.
$$

Differentiating the motor model at constant voltage gives

$$
\boxed{\dot\tau=-\frac{k_t k_e}{R}\left(\frac{\tau}{I_w}-\ddot\theta\right)}.
$$

This is where $I_w$ reenters the problem. A smaller flywheel accelerates more rapidly under the same torque, increasing back EMF and reducing the available torque. A larger flywheel can sustain the torque for longer.

For an illustrative case in which the pendulum is held stationary ($\ddot\theta=0$), the torque decays exponentially:

$$
\tau(t)=\tau(0)e^{-t/T},\qquad T=\frac{I_w}{(k_t/R)k_e}.
$$

Using the measured parameters $k_t/R=0.033\,\mathrm{Nm/V}$ and $k_e=0.138\,\mathrm{V/(rad/s)}$:

| Relative wheel inertia | Torque decay time constant |
|---:|---:|
| 0.25x | 17 ms |
| 1x | 70 ms |
| 1.5x | 105 ms |
| 4x | 279 ms |

These time constants illustrate torque decay with the pendulum held stationary, not the full coupled dynamics during a catch.

## 3. Actually catching a falling pendulum

Suppose the pendulum starts at $\theta_0$ with outward angular velocity $\dot\theta_0$. Its initial kinetic energy, associated with $I_p$, is

$$
E_{\mathrm{kin}}=\frac12 I_p\dot\theta_0^2.
$$

To stop it at some angle $\theta_s$ on its outward trajectory, the net braking moment must remove that energy:

$$
\boxed{\frac12 I_p\dot\theta_0^2=\int_{\theta_0}^{\theta_s}\left(\tau-mgl\sin\theta\right)d\theta}.
$$

The torque evolves during braking, so all of the design parameters matter. Stopping the outward motion is a necessary step; returning to upright without exhausting wheel speed or torque capacity must also be feasible.

## 4. Mechanical design tradeoffs

| Design change | Effect on catching |
|---|---|
| Larger $I_w$ | Slower wheel acceleration and torque decay; greater angular momentum capacity for a given wheel-speed range |
| Larger available motor torque | Larger instantaneous braking angle and stronger braking |
| Smaller $I_p$ | Less pendulum kinetic energy to remove at a given angular velocity |
| Motor mounted closer to pivot | Reduces $I_p$ and gravitational moment for an otherwise unchanged assembly |
| Higher available voltage | Allows greater torque at higher wheel speeds, subject to motor and driver limits |

There is no inherent mechanical advantage to mounting a reaction wheel at the tip of the pendulum. Moving the assembly toward the pivot reduces its contribution to gravitational moment and orbital inertia without reducing the reaction torque, provided that the stator remains rigidly attached to the pendulum and the rotation axes are parallel.

For an assembly of mass $m_a$ mounted a distance $d$ from the pivot, with the remaining rod unchanged, its contributions are

$$
(mgl)(d)=(mgl)_{\mathrm{rod}}+m_a gd,
$$

$$
I_p(d)=I_{p,\mathrm{rod}}+I_{a,\mathrm{cm}}^{*}+m_a d^2,
$$

where $I_{a,\mathrm{cm}}^{*}$ excludes the wheel spin inertia $I_w$. Increasing wheel inertia by adding mass can therefore also increase $I_p$ and the gravitational moment, especially when mounted far from the pivot.

## 5. Actual hardware

Measurements from `control.md`:

$$
\begin{aligned}
mgl&=0.221\;\mathrm{Nm},\\
I_p&=0.00217\;\mathrm{kg\,m^2},\\
I_w&=0.000318\;\mathrm{kg\,m^2}.
\end{aligned}
$$

At maximum voltage $U=6.7\,\mathrm V$, using the measured motor model including the friction approximation,

$$
\tau=0.033\left(U-0.12\operatorname{sign}(\dot\varphi)-0.138\dot\varphi\right),
$$

we obtain the following for positive relative wheel velocities:

| Wheel velocity | Available torque | Critical angle |
|---:|---:|---:|
| 0 rad/s | ~0.217 Nm | ~79° |
| 10 rad/s | 0.172 Nm | 51° |
| 20 rad/s | 0.126 Nm | 35° |
| 30 rad/s | 0.081 Nm | 21° |
| 40 rad/s | 0.035 Nm | 9° |

The zero-speed value is an approximation using the positive-speed friction term; the actual motor exhibits cogging and breakaway friction. These are instantaneous limits, not guaranteed catching angles.

## 6. Next step: numerical recoverability analysis

Integrate the nonlinear differential equations with a voltage-limited controller, varying mounting distance, $I_w$, initial pendulum angle, initial angular velocity, and initial relative wheel speed:

$$
\begin{aligned}
\dot\theta&=\omega_p,\\
\dot\omega_p&=\frac{mgl\sin\theta-\tau}{I_p},\\
\dot\omega_w&=\frac{\tau}{I_w}-\dot\omega_p,\\
\tau&=\frac{k_t}{R}(U-k_e\omega_w),
\qquad |U|\leq U_{\max},
\end{aligned}
$$

where $\omega_w=\dot\varphi$. Maximum opposing voltage is a useful initial braking strategy to test, but full recovery requires a suitable subsequent control law. A simulation yields a controller-dependent region of recoverability in $(\theta,\dot\theta)$ for a given initial wheel speed, rather than a single critical angle.

**Motor torque determines how hard you can brake. Flywheel inertia determines how long you can keep braking. Pendulum inertia determines how much braking is required at a given angular velocity.**
