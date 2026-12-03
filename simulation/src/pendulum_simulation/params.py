"""Measured parameters of the pendulum, see measurements/README.md and control.md "Messwerte"."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Params:
    mgl: float = 0.2207             # N m, gravity torque with the arm horizontal (scale)
    J: float = 0.00249              # kg m^2, I_p + I_w (swing period, wheel held by cogging)
    I_w: float = 0.000318           # kg m^2, wheel about its axis (pulses on the hanging pendulum)
    c: float = 0.033                # N m/V, k_t / R: torque per volt at standstill
    k_e: float = 0.138              # V/(rad/s), back-EMF
    u_0: float = 0.12               # V, friction + PWM dead time (offset of the k_e line)
    pivot_friction: float = 0.0012  # N m, dry friction of the pendulum bearing (swing decay)
    vbus: float = 11.6              # V at the ESC with the 12 V supply
    counts_per_rev: int = 4 * 2048  # both AMT103 encoders, quadrature

    @property
    def I_p(self) -> float:
        """Pendulum about the pivot, wheel mass included, wheel rotation not."""
        return self.J - self.I_w

    @property
    def v_max(self) -> float:
        """Largest voltage amplitude the ESC's SVPWM can apply, V_bus / sqrt(3)."""
        return self.vbus / math.sqrt(3)
