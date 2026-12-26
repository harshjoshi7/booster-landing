"""Validation cases. Targets were fixed in the design before any code was written."""
import math

import numpy as np
from scipy.integrate import solve_ivp

from . import mars, planner, reference, telemetry
from .planner import Limits, plan
from .sixdof import Constants, N_STATE, axis_quaternion, rk4, rot
from .vehicle import CDA_MACH, falcon

START = [10000.0, -1000.0, 100.0, -440.0, 40.0, 0.0, 27500.0]


def case(group, name, value, target, limit, unit="", relative=True, note=""):
    err = abs(value - target) / abs(target) if relative else abs(value - target)
    return dict(group=group, name=name, value=float(value), target=float(target), error=float(err), limit=limit,
                relative=relative, unit=unit, ok=bool(err <= limit), note=note)


def mars_cases():
    out = []
    g = "Mars landings"
    src = {"2010 paper": ([1500, 500, 2000], 399.4, 404.0, 78.4), "patent": ([1500, 0, 2000], 399.5, 268.0, 78.3)}
    for name, (r0, fuel, miss, tf) in src.items():
        a = mars.solve(r0, [-75, 0, 100], 78.4 if name == "2010 paper" else 78.3)
        b = mars.solve(r0, [-75, 40, 100], 77.7, goal="error")
        out += [case(g, f"{name}, pad reachable: fuel", a["fuel"], fuel, 0.01, "kg"),
                case(g, f"{name}, pad reachable: best flight time", mars.best_flight_time(r0, [-75, 0, 100], 65, 95), tf, 0.02, "s"),
                case(g, f"{name}, pad out of reach: miss", b["miss"], miss, 0.05, "m"),
                case(g, f"{name}: relaxation is exact (1 - |u|/sigma)", max(a["slack"], b["slack"]), 0.0, 1e-5, relative=False)]
    return out


def vertical_case():
    veh, lim = falcon(), Limits(throttle_max=1.0, v_touch=0.0, aero=False)
    x0 = [3800.0, 0, 0, -300.0, 0, 0, 30000.0]
    p = plan(veh, x0, (0.0, 0.0), lim, max_iter=40, tol=0.02)
    tc, tb, fuel = reference.vertical_landing(3800.0 - p.xb[-1, 0], -300.0, 30000.0, veh.T_vac, veh.c)
    return [case("Straight down, no air", "fuel against the exact formula", p.fuel, fuel, 0.001, "kg"),
            case("Straight down, no air", "ignition time", p.tc, tc, 0.01, "s")]


def problem(veh, x0, wnd, lim, p):
    k1, k2 = veh.trim_factors()
    ub = p.ub
    return dict(mach=list(CDA_MACH), cda=[float(veh.cda(m)) for m in CDA_MACH], w10=wnd[0], wdir=wnd[1], lin=k1 * veh.S_lin, cf=k2 * veh.S_cf,
                pAe=veh.pAe, c=veh.c, Gmin=veh.vac_level(veh.throttle_min), Gmax=veh.vac_level(lim.throttle_max), tilt=lim.tilt, alpha=lim.alpha,
                turn=lim.turn, q_ref=planner.Q_REF, fall_max=planner.FALL_MAX, x0=list(x0), b0=list(p.uc[0]), h_end=p.xb[-1, 0], v_touch=lim.v_touch, w_alpha=planner.W_ALPHA, w_tilt=planner.W_TILT,
                nodes={"fall": len(p.xc), "burn": len(p.xb)},
                guess={"fall": (p.xc, p.uc, p.tc), "burn": (p.xb, np.c_[ub[:, 1] / ub[:, 3], ub[:, 2] / ub[:, 3], ub[:, 3] / 1e6], p.tb)})


DRAG = (("calm", START, (0.0, 0.0)), ("8 m/s crosswind", [10000.0, -900, -300, -440, 45, 0, 27500], (8.0, 1.2)))


def drag_cases(which=DRAG):
    veh, lim, out = falcon(), Limits(), []
    for name, x0, wnd in which:
        z = planner.zero_alpha(np.array(x0), wnd)
        p = plan(veh, x0, wnd, lim, b0=z)
        # the comparison uses a fine time grid; the penalties are per node, so they are scaled to match
        keep = planner.W_ALPHA, planner.W_TILT
        planner.W_ALPHA, planner.W_TILT = keep[0] * 9 / 25, keep[1] * 21 / 41
        fine = plan(veh, x0, wnd, lim, b0=z, Nc=24, Nb=40, max_iter=40)
        # IPOPT starts from a different, worse plan, so it cannot simply inherit the planner's answer
        prob = problem(veh, x0, wnd, lim, plan(veh, x0, wnd, lim, b0=z, Nc=24, Nb=40, max_iter=25, lean=(0.0, 0.0)))
        planner.W_ALPHA, planner.W_TILT = keep
        full, best = reference.direct_collocation(prob)
        prob["guess"] = best
        free, _ = reference.direct_collocation(prob, smoothing=False)
        out.append(case("Earth landing with drag", f"{name}: fuel against IPOPT collocation", fine.fuel, full, 0.005, "kg",
                        note=f"{full - free:.0f} kg of this is the price of smooth steering"))
        out.append(case("Earth landing with drag", f"{name}: the coarser grid used in flight", p.fuel, full, 0.02, "kg"))
        out += replay(veh, x0, wnd, p, name)
    return out


def replay(veh, x0, wnd, p, name):
    """Fly the plan's control history open loop with a different integrator."""
    def leg(x, U, T, burn):
        t = np.linspace(0, T, len(U))
        f = lambda s, y: planner.rates(veh, y, np.array([np.interp(s, t, U[:, j]) for j in range(U.shape[1])]), burn, wnd)
        for a, b in zip(t[:-1], t[1:]):
            x = solve_ivp(f, (a, b), x, method="DOP853", rtol=1e-9, atol=1e-6).y[:, -1]
        return x
    x = leg(leg(np.array(x0, float), p.uc, p.tc, False), p.ub, p.tb, True)
    miss, dv = np.linalg.norm(x[:3] - p.xb[-1, :3]), np.linalg.norm(x[3:6] - p.xb[-1, 3:6])
    g = "Plan replayed by another integrator"
    return [case(g, f"{name}: touchdown position error", miss, 0, 1.0, "m", False), case(g, f"{name}: touchdown speed error", dv, 0, 0.1, "m/s", False)]


def rigid_body_cases():
    """No air, no engine: torque-free motion has exact answers."""
    veh = falcon()
    k = Constants(veh)
    g = "6-DOF rotation"
    m = 25000.0
    Ix, Iy = veh.inertia(m)
    s = [90000.0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0.8, 0.10, 0.0, m] + [0.0] * (N_STATE - 14)

    def H(s):
        return np.array(rot(s[6:10], (Ix * s[10], Iy * s[11], Iy * s[12])))
    H0, E0 = H(s), Ix * s[10] ** 2 + Iy * (s[11] ** 2 + s[12] ** 2)
    n, dt, spin = 1000, 0.01, (Ix - Iy) / Iy * s[10]
    vac = replace_air(k)
    for _ in range(n):
        s = rk4(vac, s, dt, (0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0)
    t = n * dt
    out = [case(g, "spinning top: lateral rate y after 10 s", s[11], 0.10 * math.cos(spin * t), 1e-9, "rad/s", False),
           case(g, "spinning top: lateral rate z after 10 s", s[12], 0.10 * math.sin(spin * t), 1e-9, "rad/s", False),
           case(g, "angular momentum kept (relative)", np.linalg.norm(H(s) - H0) / np.linalg.norm(H0), 0, 1e-9, "", False),
           case(g, "rotational energy kept (relative)", (Ix * s[10] ** 2 + Iy * (s[11] ** 2 + s[12] ** 2)) / E0 - 1, 0, 1e-9, "", False),
           case(g, "free fall: height after 10 s", s[0], 90000.0 - 9.80665 * t * t / 2, 1e-6, "m", False)]
    q = axis_quaternion(0.3, -0.2)
    out.append(case(g, "axis to attitude conversion", np.linalg.norm(np.array(rot(q, (1, 0, 0)))[1:] - [0.3, -0.2]), 0, 1e-12, "", False))
    return out


def replace_air(k):
    k.fin = 0.0
    return k


def telemetry_cases():
    data = telemetry.load()
    curve = telemetry.fit(data)
    out = [case("Falcon 9 telemetry", f"{m}: largest speed error in the unpowered fall", r["max_err"], 0, 5.0, "%", False)
           for m, r in telemetry.predict(curve, telemetry.PREDICT, data).items()]
    from .vehicle import CDA_M
    # The slowest point is only weakly fixed by the data: fits with different step rules differ there by 0.23 %.
    out.append(case("Falcon 9 telemetry", "stored drag curve equals the fit (largest difference)", np.max(np.abs(curve / CDA_M - 1)), 0, 0.005, "", False))
    return out


GROUPS = dict(mars=mars_cases, vertical=vertical_case, drag_calm=lambda: drag_cases(DRAG[:1]), drag_wind=lambda: drag_cases(DRAG[1:]), rigid=rigid_body_cases, telemetry=telemetry_cases)
