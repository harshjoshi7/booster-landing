"""Booster definition, mass properties and aerodynamic forces.

Positions along the body are measured in metres from the engine end. Published values are marked;
everything else is an assumption, listed in the README.
"""
from dataclasses import dataclass, replace

import numpy as np

from .atmosphere import G0, air

P0 = 101325.0
# CdA/m [m^2/kg] against Mach, fitted to four Falcon 9 landings (telemetry.py; checked by validate.py)
CDA_MACH = np.array([0.9, 1.1, 1.4, 1.7, 2.2])
CDA_M = np.array([0.5087, 0.4706, 0.5706, 0.5751, 0.7020]) * 1e-3
M_REF = 27000.0            # kg, assumed mass during those falls; turns CdA/m into CdA


@dataclass(frozen=True)
class Vehicle:
    name: str = "Falcon 9-size booster"
    m_dry: float = 22200.0          # kg, published (secondary source)
    length: float = 41.2            # m, published (secondary source)
    diameter: float = 3.66          # m, Falcon User's Guide
    T_sl: float = 845e3             # N per engine at sea level, full throttle, Falcon User's Guide
    isp_sl: float = 282.0           # s, published (secondary source)
    isp_vac: float = 311.0          # s, published (secondary source)
    n_burn: int = 1                 # engines used for the landing burn
    throttle_min: float = 0.57      # fraction of sea-level thrust: 108,300 / 190,000 lbf, Falcon User's Guide
    base_fraction: float = 0.28     # share of dry mass at the engine end (engines, thrust frame, legs)
    x_base: float = 1.5             # m, centre of that share
    x_prop: float = 8.0             # m, centre of the landing propellant
    x_cp: float = 4.0               # m, where the slender-body normal force acts (leading end)
    fin_area: float = 5.0           # m^2, effective area per axis (two grid fins)
    fin_slope: float = 3.0          # normal-force slope per rad
    fin_max: float = np.radians(20)
    fin_rate: float = np.radians(60)
    gimbal_max: float = np.radians(5)
    gimbal_rate: float = np.radians(20)
    throttle_lag: float = 0.15      # s
    rcs_torque: float = 30e3        # N m, cold-gas thrusters, each axis
    cda_scale: float = 1.0          # scales the drag curve
    legs_span: float = 18.0         # m, Falcon User's Guide class of vehicle; drawing only

    @property
    def S(self):
        return np.pi / 4 * self.diameter ** 2

    @property
    def T_vac(self):                # N, all landing engines at full throttle in vacuum
        return self.n_burn * self.T_sl * self.isp_vac / self.isp_sl

    @property
    def pAe(self):                  # N, thrust lost to sea-level pressure
        return self.T_vac - self.n_burn * self.T_sl

    @property
    def c(self):                    # m/s, vacuum exhaust velocity
        return self.isp_vac * G0

    @property
    def x_fin(self):
        return self.length - 3.0

    @property
    def x_mid(self):
        return self.length / 2

    @property
    def ref_scale(self):            # drag area relative to the Falcon 9-size body
        return self.S / (np.pi / 4 * 3.66 ** 2) * self.cda_scale

    def vac_level(self, throttle):
        """Vacuum-equivalent thrust [N] for a throttle setting given as a fraction of sea-level thrust."""
        return throttle * (self.T_vac - self.pAe) + self.pAe

    def cg(self, m):
        x_dry = self.base_fraction * self.x_base + (1 - self.base_fraction) * self.x_mid
        return (self.m_dry * x_dry + (m - self.m_dry) * self.x_prop) / m

    def inertia(self, m):
        """(roll, pitch/yaw) moments of inertia about the centre of mass [kg m^2]"""
        cg, mb = self.cg(m), self.base_fraction * self.m_dry
        ms, mp, r = self.m_dry - mb, m - self.m_dry, self.diameter / 2
        iy = mb * (self.x_base - cg) ** 2 + ms * (self.length ** 2 / 12 + r * r / 2 + (self.x_mid - cg) ** 2) + mp * (self.x_prop - cg) ** 2
        return ms * r * r + 0.5 * (mb + mp) * r * r, iy

    # normal-force areas [m^2]: q * (S_lin sin(alpha) + S_cf sin(alpha)^2)
    @property
    def S_lin(self):
        return 2.0 * self.S         # slender-body theory, 2 per rad on the base area

    @property
    def S_cf(self):
        return 1.2 * self.length * self.diameter   # cross-flow drag of a cylinder, Cd 1.2

    def trim_factors(self):
        """The fins hold the angle of attack, and their force opposes or adds to the body's.
        Net normal force = body force x these factors, at the near-empty centre of mass."""
        cg = self.cg(1.1 * self.m_dry)
        arm = self.x_fin - cg
        return 1 - (self.x_cp - cg) / arm, 1 - (self.x_mid - cg) / arm

    def cda(self, mach):
        return np.interp(mach, CDA_MACH, CDA_M) * M_REF * self.ref_scale


def falcon(**kw):
    return replace(Vehicle(), **kw)


def aero_trimmed(veh, h, w, b):
    """Force [N] on the trimmed vehicle: drag along the relative wind plus normal force.
    w = velocity relative to the air (..., 3); b = unit body axis, engines to nose (..., 3)."""
    rho, _, a = air(h)
    V = np.sqrt(np.sum(w * w, axis=-1) + 1e-6)
    q = 0.5 * rho * V * V
    e = w / V[..., None]
    n = e - np.sum(e * b, axis=-1, keepdims=True) * b
    s = np.sqrt(np.sum(n * n, axis=-1) + 1e-12)
    k1, k2 = veh.trim_factors()
    return -(q * veh.cda(V / a))[..., None] * e - (q * (k1 * veh.S_lin + k2 * veh.S_cf * s))[..., None] * n
