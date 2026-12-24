"""Independent answers used to check the planner. Nothing here shares code with planner.py."""
import math

import numpy as np

G0 = 9.80665


def vertical_landing(h0, v0, m0, T, c):
    """Exact least-fuel vertical landing in vacuum: free fall, then full constant thrust T until rest at h = 0.
    v0 is positive up. Returns (coast time, burn time, fuel)."""
    md = T / c

    def burn(tc):
        h, v = h0 + v0 * tc - G0 * tc * tc / 2, v0 - G0 * tc
        lo, hi = 0.0, 0.95 * m0 / md
        speed = lambda t: v + c * math.log(m0 / (m0 - md * t)) - G0 * t
        for _ in range(200):
            t = 0.5 * (lo + hi)
            lo, hi = (t, hi) if speed(t) < 0 else (lo, t)
        m = m0 - md * t
        return h + v * t - G0 * t * t / 2 + c * (t - m / md * math.log(m0 / m)), t
    lo, hi = 0.0, (v0 + math.sqrt(v0 * v0 + 2 * G0 * h0)) / G0
    for _ in range(200):
        tc = 0.5 * (lo + hi)
        lo, hi = (tc, hi) if burn(tc)[0] > 0 else (lo, tc)
    t = burn(tc)[1]
    return tc, t, md * t


def direct_collocation(p, smoothing=True, N=(24, 40)):
    """The Earth landing solved as one large nonlinear program (Hermite-Simpson collocation, IPOPT).

    p: plain numbers describing the problem (see validation.py). Written separately from the planner:
    different transcription, different solver, its own atmosphere and aerodynamics. Returns (fuel, solution)."""
    import casadi as ca

    def pressure(h):
        return 101325.0 * ca.power(1 - 0.0065 * h / 288.15, G0 / (287.0529 * 0.0065))

    up = lambda x, e: (x + ca.sqrt(x * x + e * e)) / 2           # max(x, 0) with a rounded corner

    def lut(M):                                                  # the straight-line drag table, corners rounded
        x, y = p["mach"], p["cda"]
        k = [0.0] + [(y[i + 1] - y[i]) / (x[i + 1] - x[i]) for i in range(len(x) - 1)] + [0.0]
        return y[0] + sum((k[i + 1] - k[i]) * up(M - x[i], 0.01) for i in range(len(x)))

    def force(h, v, b):
        ws = p["w10"] * ca.power((h - up(h - 1000, 5.0)) / 10, 1 / 7)
        w = ca.vertcat(v[0], v[1] - ws * math.cos(p["wdir"]), v[2] - ws * math.sin(p["wdir"]))
        T = 288.15 - 0.0065 * h
        rho = pressure(h) / (287.0529 * T)
        V = ca.sqrt(ca.dot(w, w) + 1e-6)
        q, e = rho * V * V / 2, w / V
        n = e - ca.dot(e, b) * b
        return -q * lut(V / ca.sqrt(1.4 * 287.0529 * T)) * e - q * (p["lin"] + p["cf"] * ca.sqrt(ca.dot(n, n) + 1e-12)) * n, e

    def limit(h, v, fall):                                   # sine of the angle of attack allowed by the side load
        ws = p["w10"] * ca.power((h - up(h - 1000, 5.0)) / 10, 1 / 7)
        w = ca.vertcat(v[0], v[1] - ws * math.cos(p["wdir"]), v[2] - ws * math.sin(p["wdir"]))
        q = 0.5 * pressure(h) / (287.0529 * (288.15 - 0.0065 * h)) * ca.dot(w, w)
        r = 1 + up(p["q_ref"] / (q + 1.0) - 1, 0.01)
        if fall:
            r = p["fall_max"] - up(p["fall_max"] - r, 0.01)
        return math.sin(p["alpha"]) * r

    def f_fall(x, u):
        b = ca.vertcat(ca.sqrt(ca.fmax(1 - u[0] ** 2 - u[1] ** 2, 0.1)), u[0], u[1])
        F, e = force(x[0], x[3:6], b)
        return ca.vertcat(x[3:6], F / x[6] - ca.vertcat(G0, 0, 0), 0), (u[0] + e[1]) ** 2 + (u[1] + e[2]) ** 2

    def f_burn(x, u):                                     # u = thrust direction angles (sines) and level
        b = ca.vertcat(ca.sqrt(ca.fmax(1 - u[0] ** 2 - u[1] ** 2, 0.1)), u[0], u[1])
        F, _ = force(x[0], x[3:6], b)
        a = (F + b * (u[2] * 1e6 - pressure(x[0]) / 101325.0 * p["pAe"])) / x[6]
        return ca.vertcat(x[3:6], a - ca.vertcat(G0, 0, 0), -u[2] * 1e6 / p["c"]), u[0] ** 2 + u[1] ** 2

    S = np.array([1000, 1000, 1000, 100, 100, 100, 1000.0])
    o = ca.Opti()
    J, last, guess, parts = 0, None, p["guess"], {}
    for name, n, f, nu, w in (("fall", N[0], f_fall, 2, p["w_alpha"]), ("burn", N[1], f_burn, 3, p["w_tilt"])):
        X, U, T = o.variable(7, n + 1), o.variable(nu, n + 1), o.variable()
        xg, ug, tg = guess[name]
        s = np.linspace(0, 1, n + 1)
        o.set_initial(X, np.array([np.interp(s, np.linspace(0, 1, len(xg)), xg[:, i]) / S[i] for i in range(7)]))
        ui = np.array([np.interp(s, np.linspace(0, 1, len(ug)), ug[:, i]) for i in range(nu)])
        o.set_initial(U, ui), o.set_initial(T, tg)
        o.subject_to(T >= 0.5)
        h, cost = T / n, 0
        for k in range(n):
            a, b = X[:, k] * S, X[:, k + 1] * S
            fa, ca_ = f(a, U[:, k])
            fb, cb = f(b, U[:, k + 1])
            xm = (a + b) / 2 + h / 8 * (fa - fb)
            fm, cm = f(xm, (U[:, k] + U[:, k + 1]) / 2)
            o.subject_to((b - a - h / 6 * (fa + 4 * fm + fb)) / S == 0)
            cost += (ca_ + 4 * cm + cb) / 6 / n
            o.subject_to(ca.sumsqr(U[:2, k + 1] - U[:2, k]) <= (p["turn"] * h) ** 2 + 1e-8)
        if smoothing:
            J += w * p["nodes"][name] * cost
        for k in range(n + 1):
            _, e = force(X[0, k] * S[0], X[3:6, k] * S[3:6], ca.vertcat(1, 0, 0))
            if name == "burn":
                o.subject_to(o.bounded(p["Gmin"] / 1e6, U[2, k], p["Gmax"] / 1e6))
                o.subject_to(U[0, k] ** 2 + U[1, k] ** 2 <= math.sin(p["tilt"]) ** 2)
            o.subject_to((U[0, k] + e[1]) ** 2 + (U[1, k] + e[2]) ** 2 <= limit(X[0, k] * S[0], X[3:6, k] * S[3:6], name == "fall") ** 2)
        if last is None:
            o.subject_to(X[:, 0] == np.array(p["x0"]) / S)
            o.subject_to(U[:, 0] == np.array(p["b0"]))
        else:
            o.subject_to(X[:, 0] == last[0]), o.subject_to(U[:2, 0] == last[1])
        last = (X[:, -1], U[:2, -1])
        parts[name] = (X, U, T)
    o.subject_to(last[0][:6] == np.array([p["h_end"], 0, 0, -p["v_touch"], 0, 0]) / S[:6])
    o.subject_to(last[1] == 0)
    o.minimize(J - last[0][6])
    o.solver("ipopt", {"print_time": 0}, {"print_level": p.get("log", 0), "max_iter": 400, "tol": 1e-6, "mu_strategy": "adaptive"})
    try:
        sol = o.solve()
    except RuntimeError:                                         # keep the last point only if it is a feasible one
        sol = o.debug
        if sol.stats()["iterations"]["inf_pr"][-1] > 1e-6:
            raise
    best = {k: (sol.value(X).T * S, sol.value(U).T, sol.value(T)) for k, (X, U, T) in parts.items()}
    return float(p["x0"][6] - sol.value(last[0][6]) * 1000.0), best
