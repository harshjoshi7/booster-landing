"""Lossless convexification of the vacuum powered-descent problem (Mars reference cases).

Acikmese & Ploen (2007); Blackmore, Acikmese & Scharf, JGCD 33(4), 2010. The thrust is bounded
below, which is not convex. The relaxation ||u|| <= sigma, with bounds on sigma, is proved exact.
Axes: x up; y, z horizontal. Control is held constant over each step (zero-order hold).
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize_scalar

from .conic import Conic

G0 = 9.80665


@dataclass(frozen=True)
class Lander:
    g: float = 3.7114                 # m/s^2
    m_wet: float = 1905.0             # kg
    m_dry: float = 1505.0             # kg
    T1: float = 4972.0                # N, lower thrust bound
    T2: float = 13260.0               # N, upper thrust bound
    alpha: float = 1.0 / (225.0 * G0 * np.cos(np.radians(27.0)))   # s/m, 1/(Isp g0 cos(cant))
    glide_slope: float = np.radians(4.0)


def solve(r0, v0, tf, lander=Lander(), steps=54, goal="fuel"):
    """goal='fuel': least propellant to the pad. goal='error': least miss distance with the propellant on board."""
    L, N, dt = lander, steps, tf / steps
    S = 100.0                                                 # length and speed scale
    R = lambda k, i: 6 * k + i
    V = lambda k, i: 6 * k + 3 + i
    o = 6 * (N + 1)
    U = lambda k, i: o + 4 * k + i                            # thrust acceleration
    SG = lambda k: o + 4 * k + 3                              # its bound sigma
    o2 = o + 4 * N
    Z = lambda k: o2 + k                                      # ln(mass)
    miss = o2 + N + 1
    c = Conic(miss + 1)
    grav = (-L.g, 0.0, 0.0)
    for i in range(3):
        c.eq({R(0, i): 1}, r0[i] / S)
        c.eq({V(0, i): 1}, v0[i] / S)
        c.eq({V(N, i): 1}, 0.0)
    c.eq({R(N, 0): 1}, 0.0)
    z_ref = np.log(L.m_wet)
    c.eq({Z(0): 1}, 0.0)                                      # Z holds ln(m) - ln(m_wet)
    if goal == "fuel":
        c.eq({R(N, 1): 1}, 0.0), c.eq({R(N, 2): 1}, 0.0)
        c.q[Z(N)] = -1.0
    else:
        c.soc([({miss: 1}, 0.0), ({R(N, 1): 1}, 0.0), ({R(N, 2): 1}, 0.0)])
        c.le({Z(N): -1}, z_ref - np.log(L.m_dry))
        c.q[miss] = 1.0
    for k in range(N):
        for i in range(3):
            c.eq({V(k + 1, i): 1, V(k, i): -1, U(k, i): -dt / S}, dt * grav[i] / S)
            c.eq({R(k + 1, i): 1, R(k, i): -1, V(k, i): -dt, U(k, i): -dt * dt / 2 / S}, dt * dt / 2 * grav[i] / S)
        c.eq({Z(k + 1): 1, Z(k): -1, SG(k): L.alpha * dt}, 0.0)
        c.soc([({SG(k): 1}, 0.0)] + [({U(k, i): 1}, 0.0) for i in range(3)])
        # bounds sigma >= T1 exp(-z), sigma <= T2 exp(-z), expanded about the full-thrust mass history
        m0 = L.m_wet - L.alpha * L.T2 * k * dt
        if m0 <= 0:
            return None
        z0, a1, a2 = np.log(m0) - z_ref, L.T1 / m0, L.T2 / m0
        c.le({SG(k): 1, Z(k): a2}, a2 * (1 + z0))
        # sigma >= a1 (1 - d + d^2/2), d = z - z0  ->  rotated cone  d^2 <= 2 (sigma/a1 - 1 + d)
        e = {SG(k): 1 / a1, Z(k): 1.0}
        c.soc([(e, -1 - z0 + 0.5), (dict(e), -1 - z0 - 0.5), ({Z(k): 1.0}, -z0)])
        c.le({Z(k): -1}, -z0)
    t = np.tan(L.glide_slope)
    for k in range(N + 1):
        c.soc([({R(k, 0): 1 / t}, 0.0), ({R(k, 1): 1, R(N, 1): -1} if k < N else {}, 0.0),
               ({R(k, 2): 1, R(N, 2): -1} if k < N else {}, 0.0)])
    x, _ = c.solve()
    if x is None:
        return None
    u = x[o:o2].reshape(N, 4)
    r = x[:o].reshape(N + 1, 6)[:, :3] * S
    m = L.m_wet * np.exp(x[o2:o2 + N + 1])
    return dict(tf=tf, r=r, m=m, u=u[:, :3], sigma=u[:, 3], fuel=L.m_wet - m[-1], miss=float(np.hypot(*r[-1, 1:])),
                slack=float(np.max(1 - np.linalg.norm(u[:, :3], axis=1) / u[:, 3])))


def best_flight_time(r0, v0, lo, hi, **kw):
    """One-dimensional search on flight time for the least fuel."""
    f = lambda tf: (lambda s: s["fuel"] if s else 1e6)(solve(r0, v0, tf, **kw))
    return float(minimize_scalar(f, bounds=(lo, hi), method="bounded", options={"xatol": 0.05}).x)
