"""Closed-loop landing: the planner's path flown by the 6-DOF booster, re-planned on the way down."""
import math
from dataclasses import dataclass

import numpy as np

from .atmosphere import G0, air, wind
from .planner import Limits, Plan, at, plan, zero_alpha
from .sixdof import Constants, axis_quaternion, body_aero, rk4, rot, rot_inv
from .vehicle import aero_trimmed

DT = 0.02                      # s, integration and control step
WN, ZETA = 2.1, 0.9            # attitude loop, rad/s
LEAD = 2 * ZETA / WN          # s, the attitude loop's lag on a moving command; the command is taken this far ahead
KPH, KDH = 1.5, 2.4           # the same, along the vertical
# Re-plans weigh smooth steering this much more than the first plan does. Saving the last kilogram again every
# second pushes the path onto its limits and leaves nothing for corrections: without this, at least 5 of 20 were lost.
RE_CALM = 6.0
T_FINAL = 2.5                  # s before touchdown when the vertical guidance switches to constant deceleration
KP, KD = 0.35, 1.2             # path-correction gains in the burn, 1/s^2 and 1/s


@dataclass(frozen=True)
class Truth:
    """What the real flight does that the planner does not know."""
    wind: tuple = None         # (speed at 10 m, direction); None = same as the forecast
    gust: float = 0.0          # m/s, standard deviation of the gusts
    gust_seed: int = 0
    drag: float = 1.0
    normal: float = 1.0
    thrust: float = 1.0
    nav_pos: tuple = (0.0, 0.0, 0.0)   # m, constant navigation error


class Gust:
    """First-order gusts, 3 s time constant. Mulberry32 random numbers so the browser repeats them exactly."""

    def __init__(self, sigma, seed):
        self.s, self.a, self.g = sigma, seed & 0xFFFFFFFF, [0.0, 0.0]

    def rand(self):
        self.a = (self.a + 0x6D2B79F5) & 0xFFFFFFFF
        t = self.a
        t = ((t ^ (t >> 15)) * (t | 1)) & 0xFFFFFFFF
        t ^= (t + (((t ^ (t >> 7)) * (t | 61)) & 0xFFFFFFFF)) & 0xFFFFFFFF
        return ((t ^ (t >> 14)) & 0xFFFFFFFF) / 4294967296.0

    def step(self, dt):
        if self.s <= 0:
            return self.g
        f = math.exp(-dt / 3.0)
        r = math.sqrt(-2 * math.log(max(self.rand(), 1e-12))) * self.s * math.sqrt(1 - f * f)
        th = 2 * math.pi * self.rand()
        self.g = [self.g[0] * f + r * math.cos(th), self.g[1] * f + r * math.sin(th)]
        return self.g


def shift(p, dt):
    """The same plan, seen dt seconds later: a starting point for the next one."""
    Nb = len(p.xb) - 1
    if p.xc is not None and dt < p.tc:
        Nc = len(p.xc) - 1
        tc, tb = p.tc - dt, p.tb
        c = [at(p, dt + min(tc * i / Nc, tc - 1e-9)) for i in range(Nc + 1)]
        return Plan(True, "", tc, tb, np.array([x[0] for x in c]), np.array([x[1] for x in c]), p.xb, p.ub)
    e = dt - p.tc
    tb = p.tb - e
    b = [at(p, p.tc + e + tb * i / Nb + 1e-9) for i in range(Nb + 1)]
    return Plan(True, "", 0.0, tb, None, None, np.array([x[0] for x in b]), np.array([x[1] for x in b]))


class Flight:
    def __init__(self, veh, x0, wnd=(0.0, 0.0), lim=Limits(), truth=Truth(), replan=True, first=None):
        """x0: planner state (position, velocity, mass)."""
        self.veh, self.k, self.wnd, self.lim, self.truth, self.replan = veh, Constants(veh), wnd, lim, truth, replan
        z = zero_alpha(np.asarray(x0, float), wnd)
        self.s = [float(v) for v in x0[:6]] + axis_quaternion(float(z[0]), float(z[1])) + [0.0] * 3 + [float(x0[6])] + [0.0] * 5
        self.gust = Gust(truth.gust, truth.gust_seed)
        self.plan = first or plan(veh, x0, wnd, lim, b0=z)
        self.t = self.t_plan = self.t_next = 0.0
        self.burning = self.cut = False    # cut: engine off just above the deck, once the fall has been stopped
        self.m0 = float(x0[6])
        self.done, self.result, self.replans, self.rejected = not self.plan.ok, None, 0, 0
        self.t_ignite = None
        self.trace = []
        self.cmd = dict(b=(float(z[0]), float(z[1])), G=0.0)
        self.t_next = 1.0
        self.area = [0.0, 0.0, 0.0]        # unexplained aerodynamic force / dynamic pressure, m^2

    # ---- guidance
    def seen(self):
        s, e = self.s, self.truth.nav_pos
        return np.array([s[0] + e[0], s[1] + e[1], s[2] + e[2], s[3], s[4], s[5], s[13]])

    def axis(self):
        return rot(self.s[6:10], (1.0, 0.0, 0.0))

    def guide(self):
        tau = self.t - self.t_plan
        p = self.plan
        if not self.burning and tau >= p.tc - self.veh.throttle_lag:
            self.burning, self.t_ignite = True, self.t
            self.t_next = self.t + 0.8
        go = p.tc + p.tb - tau
        if self.replan and self.t >= self.t_next - 1e-9 and (go > 2.0 if self.burning else p.tc - tau > 1.0):
            self.t_next = self.t + (0.5 if self.burning else 1.0)
            b = self.axis()
            q = plan(self.veh, self.seen(), tuple(self.wnd) + tuple(self.area), self.lim, b0=(b[1], b[2]), guess=shift(p, tau),
                     max_iter=4, steady=self.burning, calm=RE_CALM)
            if q.defect < 2e-3 and (q.xc is None) == self.burning and q.iters > 0 and q.history:
                self.plan, self.t_plan, p, tau = q, self.t, q, 0.0
                self.replans += 1
            else:
                self.rejected += 1
            self.trace.append((round(self.t, 2), self.burning, q.iters, round(q.defect, 5), q.why, round(q.fuel), round(q.tb, 2)))
        T = p.tc + p.tb
        x, u, burn = at(p, min(max(tau, p.tc + 1e-9) if self.burning else min(tau, p.tc - 1e-9), T))
        _, ul, bl = at(p, min(tau + LEAD, T))
        by, bz = (ul[1] / ul[3], ul[2] / ul[3]) if bl else (ul[0], ul[1])
        if not self.burning:
            self.cmd = dict(b=(float(by), float(bz)), G=0.0)
            return
        over = max(tau - T, 0.0)
        n, s = self.seen(), self.s
        ah = KPH * (x[0] - self.lim.v_touch * over - n[0]) + KDH * (x[3] - s[3])
        ay = KP * (x[1] - n[1]) + KD * (x[4] - s[4])
        az = KP * (x[2] - n[2]) + KD * (x[5] - s[5])
        G = min(max(u[3] + s[13] * ah, self.veh.vac_level(self.veh.throttle_min)), self.veh.vac_level(1.0))
        F, _, qd, pa = body_aero(self.k, s, wind(s[0], *self.wnd))
        height = max(n[0] - float(self.veh.cg(s[13])), 0.3)
        if min(go, 2 * height / max(self.lim.v_touch - s[3], 0.5)) < T_FINAL:
            # minimum thrust exceeds the weight, so stopping early means climbing away: for the last seconds hold
            # the constant deceleration that reaches the touchdown speed exactly at the deck
            b = self.axis()
            base = max(n[0] - float(self.veh.cg(s[13])) * b[0], 0.3)
            self.cut = self.cut or (base < 6.0 and s[3] > -0.7 * self.lim.v_touch)
            up = G0 + (s[3] ** 2 - self.lim.v_touch ** 2) / (2 * base)
            G = (s[13] * up - rot(s[6:10], F)[0]) / b[0] + pa / 101325.0 * self.k.pAe
            G = min(max(G, self.veh.vac_level(self.veh.throttle_min)), self.veh.vac_level(1.0))
        # tilting the body also turns it into the wind, and that force opposes the thrust's:
        # correct with the net effect, and not at all when the two nearly cancel
        k1, k2 = self.veh.trim_factors()
        thrust = G - pa / 101325.0 * self.k.pAe
        net = thrust - qd * k1 * self.k.S_lin
        if net > 0.3 * thrust:
            dy, dz = s[13] * ay / net, s[13] * az / net
            r = math.hypot(dy, dz)
            f = min(1.0, 0.1 / r) if r > 0 else 1.0
            by, bz = by + f * dy, bz + f * dz
        r, st = math.hypot(by, bz), math.sin(self.lim.tilt)
        f = min(1.0, st / r) if r > 0 else 1.0
        self.cmd = dict(b=(float(by * f), float(bz * f)), G=float(G))

    def learn(self, acc):
        """Accelerometer against model during the fall: wind and drag errors show up as an unexplained
        force. Smoothed over 2 s, frozen at ignition."""
        s = self.s
        wy, wz = wind(s[0], *self.wnd)
        w = np.array([s[3], s[4] - wy, s[5] - wz])
        F = aero_trimmed(self.veh, s[0], w, np.array(self.axis()))
        q = 0.5 * float(air(s[0])[0]) * float(w @ w)
        f = DT / 2.0
        for i in range(3):
            meas = s[13] * (acc[i] + (G0 if i == 0 else 0.0))
            self.area[i] += f * ((meas - float(F[i])) / q - self.area[i])

    # ---- attitude control
    def control(self):
        veh, k, s = self.veh, self.k, self.s
        by, bz = self.cmd["b"]
        d = rot_inv(s[6:10], (math.sqrt(max(1 - by * by - bz * bz, 0.0)), by, bz))
        Ix, Iy = veh.inertia(s[13])
        _, M, qd, p = body_aero(k, s, wind(s[0], *self.wnd))
        need = [Iy * (WN * WN * -d[2] - 2 * ZETA * WN * s[11]) - M[1], Iy * (WN * WN * d[1] - 2 * ZETA * WN * s[12]) - M[2]]
        cg = float(veh.cg(s[13]))
        fin = (k.x_fin - cg) * qd * k.fin
        T = max(s[14] - p / 101325.0 * k.pAe, 0.0)
        A_f, A_g = fin * veh.fin_max + 1e-9, T * cg * math.sin(veh.gimbal_max) + 1e-9
        out = [0.0, 0.0, 0.0, 0.0]                             # gimbal y, z; fin y, z
        rcs = [min(max(Ix * (-1.0 * s[10]), -veh.rcs_torque), veh.rcs_torque), 0.0, 0.0]
        for i, Q in enumerate(need):
            # fins first: the planner's aerodynamics assume fin trim. Then the engine, then the thrusters.
            ff = min(max(Q / A_f, -1.0), 1.0)
            Q -= ff * A_f
            fg = min(max(Q / A_g, -1.0), 1.0)
            Q -= fg * A_g
            rcs[1 + i] = min(max(Q, -veh.rcs_torque), veh.rcs_torque)
            # pitch (i = 0): torque +l q S fin_z, +cg T gimbal_z; yaw (i = 1): opposite signs, y deflections
            if i == 0:
                out[1], out[3] = fg * veh.gimbal_max, ff * veh.fin_max
            else:
                out[0], out[2] = -fg * veh.gimbal_max, -ff * veh.fin_max
        return out, rcs

    def step(self):
        if self.done:
            return
        self.guide()
        out, rcs = self.control()
        veh, s = self.veh, self.s
        G = self.cmd["G"] if self.burning and not self.cut else 0.0
        if s[13] <= veh.m_dry:
            G = 0.0
        s[14] = G + (s[14] - G) * math.exp(-DT / veh.throttle_lag) if G > 0 else 0.0
        for i, (v, rate) in enumerate(((out[0], veh.gimbal_rate), (out[1], veh.gimbal_rate), (out[2], veh.fin_rate), (out[3], veh.fin_rate))):
            s[15 + i] += min(max(v - s[15 + i], -rate * DT), rate * DT)
        w = wind(s[0], *(self.truth.wind or self.wnd))
        g = self.gust.step(DT)
        self.air = (float(w[0]) + g[0], float(w[1]) + g[1])
        self.rcs = rcs
        v0 = s[3:6]
        self.s = rk4(self.k, s, DT, self.air, rcs, self.truth.normal, self.truth.drag, self.truth.thrust)
        self.t += DT
        s = self.s
        if not self.burning:
            self.learn([(b - a) / DT for a, b in zip(v0, s[3:6])])
        b = self.axis()
        base = s[0] - float(veh.cg(s[13])) * b[0]
        if base <= 0 or self.t > 200:
            self.finish(base, b)

    def finish(self, base, b):
        s = self.s
        cg = float(self.veh.cg(s[13]))
        y, z = s[1] - cg * b[1], s[2] - cg * b[2]
        self.result = dict(t=self.t, miss=math.hypot(y, z), y=y, z=z, v_down=-s[3], v_side=math.hypot(s[4], s[5]),
                           tilt=math.degrees(math.acos(min(b[0], 1.0))), rate=math.degrees(math.hypot(s[11], s[12])),
                           fuel=self.m0 - s[13], left=s[13] - self.veh.m_dry, replans=self.replans, rejected=self.rejected)
        self.done = True

    def run(self, log_every=0):
        log, i = [], 0
        while not self.done:
            if log_every and i % log_every == 0:
                log.append([self.t] + list(self.s) + list(self.cmd["b"]) + [self.cmd["G"]])
            self.step()
            i += 1
        self.log = np.array(log)
        return self.result
