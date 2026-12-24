"""Fuel-optimal landing plan with drag and wind, by successive convexification.

Point-mass model with two phases of free duration:
  fall: engine off, steered by tilting the body with the grid fins;
  burn: engine on, thrust along the body axis, between the throttle limits.
The nonlinear equations are integrated across each interval with RK4 and linearised by finite
differences about the last answer; a convex problem is solved for a better answer; repeat until
the steps stop. State: position (up, y, z) of the centre of mass, velocity, mass.
Controls. Fall: lateral components of the body axis. Burn: vacuum thrust vector and its bound G.
"""
from dataclasses import dataclass, field

import numpy as np

from .atmosphere import G0, air, wind
from .conic import Conic
from .vehicle import aero_trimmed

SX = np.array([1000.0, 1000, 1000, 100, 100, 100, 1000])
SF, SB = 0.1, 1e5                       # control scales: body-axis component, thrust [N]
ST = 10.0                               # s
W_ALPHA = 0.5                           # penalty on (sine of angle of attack)^2 per node of the fall, in tonnes
W_LEVEL = 12.0                          # re-plans in the burn: penalty on (thrust - planned ceiling)^2 / ceiling^2
W_MISS = 50.0                           # the same re-plans: cost of the miss, tonnes per km
W_OVER = 2.0                            # going past the angle-of-attack limit, tonnes per unit sine and node
W_TILT = 0.15                           # the same on the sine of the thrust tilt during the burn
Q_REF = 30e3                            # Pa, dynamic pressure up to which the full angle-of-attack limit is relaxed
FALL_MAX = 2.0                          # in the fall the angle may grow to at most this many times the limit
SUB = 4                                 # RK4 steps per interval


@dataclass(frozen=True)
class Limits:
    throttle_max: float = 0.80          # planned ceiling; the rest is margin for corrections
    throttle_min: float = None          # None: the vehicle's own minimum
    tilt: float = np.radians(20)        # from vertical, during the burn
    alpha: float = np.radians(8)        # angle of attack at Q_REF and above; at lower dynamic pressure the
                                        # side load q x alpha is what is limited, so the angle may grow
    turn: float = np.radians(5)         # rad/s, body-axis turn rate
    v_touch: float = 1.5                # m/s, planned touchdown speed
    aero: bool = True


@dataclass
class Plan:
    ok: bool
    why: str
    tc: float                           # s, fall time before ignition
    tb: float                           # s, burn time
    xc: np.ndarray                      # (Nc+1, 7) fall states (None once burning)
    uc: np.ndarray                      # (Nc+1, 2)
    xb: np.ndarray                      # (Nb+1, 7) burn states
    ub: np.ndarray                      # (Nb+1, 4)
    fuel: float = 0.0
    cost: float = 0.0                   # what the planner minimises: -landed mass [t] + smoothing penalties
    iters: int = 0
    defect: float = 0.0
    history: list = field(default_factory=list)


def rates(veh, x, u, burn, wnd, aero=True):
    h, v, m = x[..., 0], x[..., 3:6], x[..., 6]
    if burn:
        T, G = u[..., :3], u[..., 3]
        b = T / np.sqrt(np.sum(T * T, axis=-1, keepdims=True) + 1e-6)
        thrust = T * (1 - air(h)[1] / 101325.0 * veh.pAe / G)[..., None] if aero else T
        md = -G / veh.c
    else:
        b = np.stack([np.sqrt(np.maximum(1 - u[..., 0] ** 2 - u[..., 1] ** 2, 0.0)), u[..., 0], u[..., 1]], -1)
        thrust, md = 0.0, np.zeros_like(m)
    F = thrust
    if aero:
        wy, wz = wind(h, *wnd[:2])
        w = np.stack([v[..., 0], v[..., 1] - wy, v[..., 2] - wz], -1)
        F = F + aero_trimmed(veh, h, w, b)
        if len(wnd) > 2:
            F = F + (0.5 * air(h)[0] * np.sum(w * w, axis=-1))[..., None] * np.array(wnd[2:])
    a = F / m[..., None] - np.array([G0, 0.0, 0.0])
    return np.concatenate([v, a, md[..., None]], -1)


def shoot(veh, x, u0, u1, dt, burn, wnd, aero=True):
    """RK4 across one interval, control linear from u0 to u1. dt broadcasts over the batch."""
    d = np.asarray(dt)[..., None] / SUB
    for i in range(SUB):
        ua, um, ub = (u0 + (u1 - u0) * s for s in (i / SUB, (i + 0.5) / SUB, (i + 1) / SUB))
        k1 = rates(veh, x, ua, burn, wnd, aero)
        k2 = rates(veh, x + d / 2 * k1, um, burn, wnd, aero)
        k3 = rates(veh, x + d / 2 * k2, um, burn, wnd, aero)
        k4 = rates(veh, x + d * k3, ub, burn, wnd, aero)
        x = x + d / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def linearise(veh, X, U, dt, burn, wnd, aero):
    """End states and scaled Jacobians for all intervals at once: d(x1/SX) / d(x0/SX, u0/SU, u1/SU, T/ST)"""
    N, nu = len(X) - 1, U.shape[1]
    SU = np.full(nu, SB if burn else SF)
    nv = 7 + 2 * nu + 1
    eps = 1e-5
    x0 = np.repeat(X[:-1, None], nv + 1, 1)
    u0, u1 = np.repeat(U[:-1, None], nv + 1, 1), np.repeat(U[1:, None], nv + 1, 1)
    d = np.full((N, nv + 1), dt)
    for j in range(7):
        x0[:, j + 1, j] += eps * SX[j]
    for j in range(nu):
        u0[:, 8 + j, j] += eps * SU[j]
        u1[:, 8 + nu + j, j] += eps * SU[j]
    d[:, nv] += eps * ST / N
    F = shoot(veh, x0, u0, u1, d, burn, wnd, aero)
    J = np.swapaxes(F[:, 1:] - F[:, :1], 1, 2) / eps / SX[:, None]
    return F[:, 0], J


def zero_alpha(x, wnd):
    wy, wz = wind(x[0], *wnd[:2])
    w = np.array([x[3], x[4] - wy, x[5] - wz])
    return -w[1:] / np.linalg.norm(w)


def alpha_limit(x, wnd, sa, most=0.5):
    """Limit on sin(angle of attack) in state x, never above `most`. In the burn 0.5 is treated as no limit."""
    wy, wz = wind(x[0], *wnd[:2])
    q = 0.5 * float(air(x[0])[0]) * (x[3] ** 2 + (x[4] - wy) ** 2 + (x[5] - wz) ** 2)
    return min(most, sa * max(1.0, Q_REF / max(q, 1.0)))


def zero_alpha_lin(x, wnd):
    """zero_alpha and its derivatives with respect to height and velocity (scaled by SX): shape (2, 4)"""
    z, D = zero_alpha(x, wnd), np.zeros((2, 4))
    for n, j in enumerate((0, 3, 4, 5)):
        y = np.array(x, float)
        y[j] += 1e-4 * SX[j]
        D[:, n] = (zero_alpha(y, wnd) - z) / 1e-4
    return z, D


def alpha_limit_lin(x, wnd, sa, most=0.5):
    """alpha_limit and its derivatives, in the same form: shape (4,)"""
    a, d = alpha_limit(x, wnd, sa, most), np.zeros(4)
    for n, j in enumerate((0, 3, 4, 5)):
        y = np.array(x, float)
        y[j] += 1e-4 * SX[j]
        d[n] = (alpha_limit(y, wnd, sa, most) - a) / 1e-4
    return a, d


def first_guess(veh, x0, wnd, lim, h_end, G, Nc, Nb, burning=False, lean=(0.0, 0.0)):
    """Fall, then brake against the velocity at full planned thrust; ignition chosen to stop at the pad height."""
    def fall(tc):
        x = np.array(x0, float)
        X, U = [x], [zero_alpha(x, wnd)]
        for k in range(Nc):
            x = shoot(veh, x, U[-1], U[-1], tc / Nc, False, wnd, lim.aero)
            X.append(x), U.append(zero_alpha(x, wnd) + (k + 1) / Nc * np.array(lean))
        return np.array(X), np.array(U)

    def brake(x, g):
        X, dt = [x], 0.1
        while x[3] < -2.0 and len(X) < 1500 and x[6] > 0.3 * veh.m_dry:
            d = -x[3:6] / np.linalg.norm(x[3:6])
            u = np.r_[g * d, g]
            x = shoot(veh, x, u, u, dt, True, wnd, lim.aero)
            X.append(x)
        return np.array(X)
    if burning:
        lo, hi = veh.vac_level(lim.throttle_min or veh.throttle_min), G
        for _ in range(12):                                  # constant thrust that stops at the pad
            g = 0.5 * (lo + hi)
            if brake(np.array(x0, float), g)[-1, 0] > h_end:
                hi = g
            else:
                lo = g
        tc, Xc, Uc = 0.0, None, None
        Xs = brake(np.array(x0, float), g)
    else:
        lo, hi = 0.0, 1.0
        while fall(hi)[0][-1, 0] > h_end and hi < 200:
            hi *= 1.5
        for _ in range(18):
            tc = 0.5 * (lo + hi)
            if brake(fall(tc)[0][-1], G)[-1, 0] > h_end:
                lo = tc
            else:
                hi = tc
        g = G
        Xc, Uc = fall(tc)
        Xs = brake(Xc[-1], G)
    tb = max(0.1 * (len(Xs) - 1), 2.0)
    s = np.linspace(0, len(Xs) - 1, Nb + 1)
    Xb = np.array([np.interp(s, np.arange(len(Xs)), Xs[:, j]) for j in range(7)]).T
    d = -Xb[:, 3:6] / np.linalg.norm(Xb[:, 3:6], axis=1, keepdims=True)
    d[-3:] = d[-4]
    d[-1] = (1.0, 0.0, 0.0)
    # slide the guess sideways so that it ends at the pad at the touchdown speed
    total, off = tc + tb, Xb[-1].copy() - np.array([h_end, 0, 0, -lim.v_touch, 0, 0, Xb[-1, 6]])
    s = (tc + np.linspace(0, tb, Nb + 1)) / total
    Xb -= s[:, None] ** 2 * off
    Xb[:, 4:6] -= (2 * s / total)[:, None] * off[1:3] * (1 - s[:, None])
    if Xc is not None:
        s = np.linspace(0, tc, Nc + 1) / total
        Xc -= s[:, None] ** 2 * off
        Xc[:, 4:6] -= (2 * s / total)[:, None] * off[1:3] * (1 - s[:, None])
    return tc, tb, Xc, Uc, Xb, np.c_[g * d, np.full(Nb + 1, g)]


def plan(veh, x0, wnd=(0.0, 0.0), lim=Limits(), b0=None, burning=False, guess=None, Nc=8, Nb=20, max_iter=25, tol=0.5, reserve=0.0, steady=False, lean=None, calm=1.0):
    """Least-propellant landing from state x0 at the pad, which is at the origin.

    wnd: (wind speed at 10 m, direction it blows to), optionally followed by three areas [m^2]: a measured
    force the model does not explain, divided by dynamic pressure.
    b0: current lateral body-axis components, or None if free. guess: an earlier Plan to start from.
    tol: largest state change between iterations, in metres-equivalent, for convergence.
    steady: used for re-plans during the burn. Full throttle is allowed, but thrust is held near the planned
    ceiling, so that the margin is spent only on corrections. The sideways miss is minimised rather than
    forced to zero, so a correction that is too large still gives the closest safe landing.
    calm: multiplies the weight on a small angle of attack during the fall.
    lean: extra lateral body axis in the first guess, reached at ignition. A fall held at an angle to the air
    brakes harder, and a guess with no angle can get stuck short of that. None: try leaning
    away from the pad, to the left and to the right of it, and keep the cheaper plan."""
    x0 = np.asarray(x0, float)
    w_alpha = W_ALPHA * calm
    if guess is None and lean is None:
        d = 0.07 * x0[1:3] / max(float(np.hypot(x0[1], x0[2])), 1.0)
        args = dict(Nc=Nc, Nb=Nb, max_iter=max_iter, tol=tol, reserve=reserve, steady=steady)
        best = None
        for lean in ((d[0] - d[1], d[1] + d[0]), (d[0] + d[1], d[1] - d[0]), (0.0, 0.0)):
            if best is not None and best.ok and lean == (0.0, 0.0):
                break                                         # only needed when both others failed
            p = plan(veh, x0, wnd, lim, b0, burning, lean=lean, **args)
            if best is None or (p.ok, -p.cost) > (best.ok, -best.cost):
                best = p
        return best
    tmin = veh.throttle_min if lim.throttle_min is None else lim.throttle_min
    Gmin, Gmax = veh.vac_level(tmin), veh.vac_level(lim.throttle_max)
    Gplan = Gmax
    if steady:
        Gmax = veh.vac_level(1.0)
    m_end = max(x0[6] - 0.1 * veh.m_dry, 1.03 * veh.m_dry) if guess is None else guess.xb[-1, 6]
    h_end = float(veh.cg(m_end))                              # height of the centre of mass with the engines at the pad
    if guess is None:
        tc, tb, Xc, Uc, Xb, Ub = first_guess(veh, x0, wnd, lim, h_end, Gmax, Nc, Nb, burning, lean)
    else:
        tc, tb, Xc, Uc, Xb, Ub = guess.tc, guess.tb, guess.xc, guess.uc, guess.xb, guess.ub
        burning = Xc is None
    if burning:
        Xc = Uc = None
        Xb = Xb.copy()
        Xb[0] = x0
    else:
        Xc = Xc.copy()
        Xc[0] = x0
    nc = 0 if burning else Nc + 1
    nb = Nb + 1
    pen, trust = 100.0, 1.0 if guess is None else 2.0
    st, sa, tr = np.sin(lim.tilt), np.sin(lim.alpha), lim.turn

    if b0 is not None:                                        # a body already past the limit is allowed to return
        sa = max(sa, float(np.linalg.norm(np.asarray(b0) - zero_alpha(x0, wnd))) + 0.01)

    # variable layout
    XC = lambda k, i: 7 * k + i
    o1 = 7 * nc
    UC = lambda k, i: o1 + 2 * k + i
    o2 = o1 + 2 * nc
    XB = lambda k, i: o2 + 7 * k + i
    o3 = o2 + 7 * nb
    UB = lambda k, i: o3 + 4 * k + i
    TC = o3 + 4 * nb
    TB = TC + 1
    ni = (0 if burning else Nc) + Nb                          # intervals
    o4 = TB + 1
    NU = lambda k, i: o4 + 7 * k + i                          # slack in the dynamics
    AB = lambda k, i: o4 + 7 * ni + 7 * k + i                 # its absolute value
    MISS = o4 + 14 * ni                                       # sideways miss, km (steady only)
    AL = lambda k, i: MISS + 1 + 2 * k + i                    # angle of attack in the fall (sine, two components)
    SL = lambda k: MISS + 1 + 2 * nc + k                      # overshoot of the angle-of-attack limit
    n = MISS + 1 + 2 * nc + nc + nb

    def defects(tc, tb, Xc, Uc, Xb, Ub):
        e = [(shoot(veh, Xb[:-1], Ub[:-1], Ub[1:], np.full(Nb, tb / Nb), True, wnd, lim.aero) - Xb[1:]) / SX]
        if not burning:
            e.insert(0, (shoot(veh, Xc[:-1], Uc[:-1], Uc[1:], np.full(Nc, tc / Nc), False, wnd, lim.aero) - Xc[1:]) / SX)
        return np.concatenate(e)

    def smooth(Xc, Uc, Xb, Ub):
        j = W_TILT * float(np.sum(Ub[:, 1:3] ** 2)) / Gmax ** 2
        if steady:
            j += W_LEVEL * float(np.sum((Ub[:, 3] - Gplan) ** 2)) / Gplan ** 2 + W_MISS * float(np.hypot(Xb[-1, 1], Xb[-1, 2])) / 1000.0
        if Xc is not None:
            j += w_alpha * sum(float(np.sum((u - zero_alpha(x, wnd)) ** 2)) for x, u in zip(Xc, Uc))
        return j

    def over(Xc, Uc, Xb, Ub):
        """how far each node is past the angle-of-attack limit"""
        a = [] if Xc is None else [np.linalg.norm(u - zero_alpha(x, wnd)) - alpha_limit(x, wnd, sa, FALL_MAX * sa) for x, u in zip(Xc, Uc)]
        if lim.aero:
            for x, u in zip(Xb, Ub):
                sk = alpha_limit(x, wnd, sa)
                if sk < 0.5:
                    a.append(np.linalg.norm(u[1:3] / u[3] - zero_alpha(x, wnd)) - sk)
        return np.maximum(a, 0.0) if a else np.zeros(1)

    cost = lambda Xc, Uc, Xb, Ub, d: -Xb[-1, 6] / 1000.0 + smooth(Xc, Uc, Xb, Ub) + W_OVER * float(np.sum(over(Xc, Uc, Xb, Ub))) + pen * float(np.sum(np.abs(d)))
    dfc = defects(tc, tb, Xc, Uc, Xb, Ub)
    J_old = cost(Xc, Uc, Xb, Ub, dfc)
    hist, why, step, it, done = [], "did not converge", np.inf, 0, False
    lin = None
    while it < max_iter:
        it += 1
        if lin is None:
            lin = (None if burning else linearise(veh, Xc, Uc, tc / Nc, False, wnd, lim.aero),
                   linearise(veh, Xb, Ub, tb / Nb, True, wnd, lim.aero))
        c = Conic(n)
        c.q[XB(Nb, 6)] = -1.0
        for k in range(ni):
            for i in range(7):
                c.q[AB(k, i)] = pen
                c.le({NU(k, i): 1, AB(k, i): -1}, 0.0)
                c.le({NU(k, i): -1, AB(k, i): -1}, 0.0)
        c.p[:o4] = 1e-7
        c.p[MISS + 1:SL(0)] = 2 * w_alpha * SF ** 2
        c.q[SL(0):] = W_OVER
        for k in range(nc + nb):
            c.le({SL(k): -1}, 0.0)
        for k in range(nb):
            if steady:
                c.p[UB(k, 3)] = 2 * W_LEVEL * (SB / Gplan) ** 2
                c.q[UB(k, 3)] = -2 * W_LEVEL * SB / Gplan
            for i in (1, 2):
                c.p[UB(k, i)] = 2 * W_TILT * (SB / Gmax) ** 2

        def dynamics(F, J, X, U, XX, UU, tt, T, N, nu, off):
            SU = SB if nu == 4 else SF
            for k in range(N):
                for i in range(7):
                    row = {XX(k + 1, i): 1.0, NU(off + k, i): -1.0}
                    rhs = F[k, i] / SX[i]
                    for j in range(7):
                        row[XX(k, j)] = -J[k, i, j]
                        rhs -= J[k, i, j] * X[k, j] / SX[j]
                    for j in range(nu):
                        row[UU(k, j)] = -J[k, i, 7 + j]
                        row[UU(k + 1, j)] = -J[k, i, 7 + nu + j]
                        rhs -= (J[k, i, 7 + j] * U[k, j] + J[k, i, 7 + nu + j] * U[k + 1, j]) / SU
                    row[tt] = -J[k, i, 7 + 2 * nu]
                    rhs -= J[k, i, 7 + 2 * nu] * T / ST
                    c.eq(row, rhs)
        first = XB if burning else XC
        for i in range(7):
            c.eq({first(0, i): 1}, x0[i] / SX[i])
        # fall
        if burning:
            c.eq({TC: 1}, 0.0)
        else:
            dynamics(*lin[0], Xc, Uc, XC, UC, TC, tc, Nc, 2, 0)
            for i in range(7):
                c.eq({XB(0, i): 1, XC(Nc, i): -1}, 0.0)
            for k in range(nc):
                z, D = zero_alpha_lin(Xc[k], wnd)
                for i in range(2):
                    row, rhs = {AL(k, i): 1.0, UC(k, i): -1.0}, -z[i] / SF
                    for j, m in enumerate((0, 3, 4, 5)):
                        row[XC(k, m)] = D[i, j] / SF
                        rhs += D[i, j] / SF * Xc[k, m] / SX[m]
                    c.eq(row, rhs)
                sk, dk = alpha_limit_lin(Xc[k], wnd, sa, FALL_MAX * sa)
                row, const = {SL(k): 1 / SF}, sk / SF
                for j, m in enumerate((0, 3, 4, 5)):
                    row[XC(k, m)] = dk[j] / SF
                    const -= dk[j] / SF * Xc[k, m] / SX[m]
                c.soc([(row, const)] + [({AL(k, i): 1}, 0.0) for i in range(2)])
                if k < Nc:
                    c.soc([({TC: tr * ST / Nc / SF}, 1e-3 / SF)] + [({UC(k + 1, i): 1, UC(k, i): -1}, 0.0) for i in range(2)])
            if b0 is not None:
                for i in range(2):
                    c.eq({UC(0, i): 1}, b0[i] / SF)
            c.le({TC: -1}, 0.0)
            for i in range(2):                                # the burn starts along the body axis
                b = Ub[0, 1 + i] / Ub[0, 3]
                c.eq({UB(0, 1 + i): 1, UC(Nc, i): -Ub[0, 3] * SF / SB, UB(0, 3): -b}, -b * Ub[0, 3] / SB)
        # burn
        dynamics(*lin[1], Xb, Ub, XB, UB, TB, tb, Nb, 4, ni - Nb)
        c.le({TB: -1}, -0.5 / ST)
        for k in range(nb):
            c.soc([({UB(k, 3): 1}, 0.0)] + [({UB(k, i): 1}, 0.0) for i in range(3)])
            c.le({UB(k, 3): 1}, Gmax / SB)
            c.le({UB(k, 3): -1}, -Gmin / SB)
            c.soc([({UB(k, 3): st}, 0.0)] + [({UB(k, i): 1}, 0.0) for i in (1, 2)])
            if k > 0:
                c.le({XB(k, 0): -1}, -(h_end - 0.5) / SX[0])
            g = Ub[k, 3]
            sk, dk = alpha_limit_lin(Xb[k], wnd, sa)
            if lim.aero and sk < 0.5:
                z, D = zero_alpha_lin(Xb[k], wnd)
                row, const = {UB(k, 3): sk, SL(nc + k): g / SB}, 0.0
                for j, m in enumerate((0, 3, 4, 5)):
                    row[XB(k, m)] = dk[j] * g / SB
                    const -= dk[j] * g / SB * Xb[k, m] / SX[m]
                e = [(row, const)]
                for i in range(2):
                    row, const = {UB(k, 1 + i): 1.0, UB(k, 3): -z[i]}, 0.0
                    for j, m in enumerate((0, 3, 4, 5)):
                        row[XB(k, m)] = -D[i, j] * g / SB
                        const += D[i, j] * g / SB * Xb[k, m] / SX[m]
                    e.append((row, const))
                c.soc(e)
            if k < Nb:
                e = [({TB: tr * ST / Nb}, 1e-3)]                # change of the body axis T / G, linearised
                for i in (1, 2):
                    row = {}
                    for m, sign in ((k + 1, 1.0), (k, -1.0)):
                        row[UB(m, i)] = sign * SB / Ub[m, 3]
                        row[UB(m, 3)] = -sign * SB * Ub[m, i] / Ub[m, 3] ** 2
                    e.append((row, sum(sign * Ub[m, i] / Ub[m, 3] for m, sign in ((k + 1, 1.0), (k, -1.0)))))
                c.soc(e)
        if burning and b0 is not None:
            for i in range(2):
                c.eq({UB(0, 1 + i): 1, UB(0, 3): -b0[i]}, 0.0)
        target = (h_end, 0.0, 0.0, -lim.v_touch, 0.0, 0.0)
        for i in range(6):
            if not (steady and i in (1, 2)):
                c.eq({XB(Nb, i): 1}, target[i] / SX[i])
        if steady:
            c.soc([({MISS: 1}, 0.0), ({XB(Nb, 1): 1}, 0.0), ({XB(Nb, 2): 1}, 0.0)])
            c.q[MISS] = W_MISS
        else:
            c.eq({MISS: 1}, 0.0)
        c.eq({UB(Nb, 1): 1}, 0.0), c.eq({UB(Nb, 2): 1}, 0.0)
        c.le({XB(Nb, 6): -1}, -(veh.m_dry + reserve) / SX[6])
        # trust region
        for t, val in ((TC, tc), (TB, tb)):
            if burning and t == TC:
                continue
            c.le({t: 1}, (val + 3.0 * trust) / ST), c.le({t: -1}, -(val - 3.0 * trust) / ST)
        for X, XX, m in ((Xc, XC, nc), (Xb, XB, nb)):
            for k in range(1, m):
                c.soc([({}, trust)] + [({XX(k, i): 1}, -X[k, i] / SX[i]) for i in range(6)])
        for k in range(nb):
            c.soc([({}, 3.0 * trust)] + [({UB(k, i): 1}, -Ub[k, i] / SB) for i in range(3)])

        sol, status = c.solve()
        if sol is None:
            why = "no landing meets the limits" if "Infeasible" in status else "solver stopped: " + status
            break
        nXb, nUb = sol[o2:o3].reshape(nb, 7) * SX, sol[o3:TC].reshape(nb, 4) * SB
        nXc, nUc = (None, None) if burning else (sol[:o1].reshape(nc, 7) * SX, sol[o1:o2].reshape(nc, 2) * SF)
        ntc, ntb = max(sol[TC] * ST, 0.0) if not burning else 0.0, sol[TB] * ST
        nd = defects(ntc, ntb, nXc, nUc, nXb, nUb)
        J_new = cost(nXc, nUc, nXb, nUb, nd)
        J_lin = -sol[XB(Nb, 6)] + smooth(None, None, nXb, nUb) + w_alpha * SF ** 2 * float(np.sum(sol[MISS + 1:SL(0)] ** 2)) + W_OVER * float(np.sum(sol[SL(0):])) + pen * float(np.sum(np.abs(sol[o4:o4 + 7 * ni])))
        step = 1000.0 * float(np.max(np.abs((nXb - Xb)[:, :6] / SX[:6])))
        ratio = (J_old - J_new) / max(J_old - J_lin, 1e-9)
        accept = J_new < J_old + 1e-6 or step < tol or (it == 1 and guess is None)
        hist.append((float(veh_fuel(x0, nXb)), step, float(np.sum(np.abs(nd))), float(trust), bool(accept)))
        if accept:
            tc, tb, Xc, Uc, Xb, Ub = ntc, ntb, nXc, nUc, nXb, nUb
            dfc, J_prev, J_old, lin = nd, J_old, J_new, None
            if ratio > 0.7:
                trust = min(trust * 2, 4.0)
            elif ratio < 0.25:
                trust *= 0.5
            if step < tol or (abs(J_prev - J_new) < 2e-5 and np.max(np.abs(nd)) < 1e-4):
                done = True
                break
        else:
            trust *= 0.3
            if trust < 1e-4:
                break
    big = float(np.max(np.abs(dfc)))
    past = float(np.max(over(Xc, Uc, Xb, Ub)))
    if big > 1e-4 or past > 3e-3:                             # physics or limits not met: not a landing
        done, why = False, "no landing meets the limits" if done or "limits" in why else why
    else:
        done = True                                           # meets everything, even if not yet the very best
    return Plan(done, "" if done else why, tc, tb, Xc, Uc, Xb, Ub, float(x0[6] - Xb[-1, 6]), float(J_old), it, big, hist)


def veh_fuel(x0, Xb):
    return x0[6] - Xb[-1, 6]


def at(p, t):
    """Planned state, control and phase at t seconds after the plan's start."""
    if p.xc is not None and t < p.tc:
        s, X, U, burn = t / p.tc * (len(p.xc) - 1), p.xc, p.uc, False
    else:
        s, X, U, burn = (t - p.tc) / p.tb * (len(p.xb) - 1), p.xb, p.ub, True
    s = min(max(s, 0.0), len(X) - 1.0)
    k = min(int(s), len(X) - 2)
    f = s - k
    # cubic Hermite in position keeps the speed consistent; linear elsewhere
    x = X[k] * (1 - f) + X[k + 1] * f
    d = (p.tb if burn else p.tc) / (len(X) - 1)
    x[:3] = ((1 + 2 * f) * (1 - f) ** 2 * X[k, :3] + f * (1 - f) ** 2 * d * X[k, 3:6]
             + f * f * (3 - 2 * f) * X[k + 1, :3] - f * f * (1 - f) * d * X[k + 1, 3:6])
    return x, U[k] * (1 - f) + U[k + 1] * f, burn
