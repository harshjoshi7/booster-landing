"""Drag per unit mass of a returning Falcon 9 first stage, from public webcast telemetry.

Data: data/falcon9_descents.csv, half-second averages of speed and altitude for seven landings,
taken from github.com/shahar603/Telemetry-Data (public domain). Only the unpowered fall between
the entry burn and the landing burn is used. Mass is not public, so only CdA/m can be found.
"""
import csv
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import least_squares

from .atmosphere import G0, air

FILE = Path(__file__).resolve().parent.parent / "data" / "falcon9_descents.csv"
FIT = ("NROL-76", "SpaceX CRS-11", "SAOCOM 1A", "Iridium NEXT 8")
PREDICT = ("SpaceX CRS-12", "X-37B OTV-5", "ZUMA")
MACH = np.array([0.9, 1.1, 1.4, 1.7, 2.2])
H_START = 11000.0                                 # m, fit and prediction start here


def load():
    """mission -> (t, speed, altitude) over the unpowered fall below H_START"""
    rows = {}
    for r in csv.DictReader(open(FILE)):
        t, t0, t1 = float(r["time_s"]), float(r["entry_burn_end_s"]), float(r["landing_burn_start_s"])
        if t0 + 3 <= t <= t1 - 1 and float(r["altitude_m"]) <= H_START:
            rows.setdefault(r["mission"], []).append((t, float(r["speed_m_s"]), float(r["altitude_m"])))
    return {k: np.array(v).T for k, v in rows.items()}


def fall(t, v0, h0, gamma0, cda_m):
    """Unpowered fall: speed and altitude at times t. gamma is the angle below horizontal."""
    def f(_, y):
        v, gam, h = y
        rho, _, a = air(h)
        return [G0 * np.sin(gam) - 0.5 * rho * v * v * np.interp(v / a, MACH, cda_m), G0 * np.cos(gam) / v, -v * np.sin(gam)]
    s = solve_ivp(f, (t[0], t[-1]), [v0, gamma0, h0], t_eval=t, max_step=0.5, rtol=1e-7)
    return s.y[0], s.y[2]


def start(d):
    """Initial speed, altitude and descent angle, from straight-line and quadratic fits (altitude is rounded to 100 m)."""
    t, v, h = d
    n = min(len(t), 16)
    x = t[:n] - t[0]
    v0 = np.polyfit(x, v[:n], 2)[2]
    c = np.polyfit(x, h[:n], 2)
    return v0, c[2], np.arcsin(np.clip(-c[1] / v0, 0.5, 0.999))


def fit(data=None, missions=FIT):
    """CdA/m [m^2/kg] at the MACH points, from the speed histories of the fitted missions.
    Each mission's descent angle is a free nuisance parameter in the fit."""
    data = data or load()
    st = {k: start(data[k]) for k in missions}

    def res(p):
        out = []
        for i, k in enumerate(missions):
            t, v, h = data[k]
            vs, hs = fall(t, st[k][0], st[k][1], p[len(MACH) + i], p[:len(MACH)] * 1e-3)
            out += [(vs - v) / 2.0, (hs - h) / 100.0]
        return np.concatenate(out)
    p0 = np.r_[np.full(len(MACH), 0.55), [st[k][2] for k in missions]]
    return least_squares(res, p0, bounds=(np.r_[np.full(len(MACH), 0.1), np.full(len(missions), 0.5)],
                                         np.r_[np.full(len(MACH), 1.5), np.full(len(missions), np.pi / 2)]),
                         jac="3-point", xtol=1e-12, ftol=1e-12, gtol=1e-12).x[:len(MACH)] * 1e-3


def predict(cda_m, missions=PREDICT, data=None):
    """Predict each mission's fall from its own start; returns the largest and final speed errors [%]."""
    data = data or load()
    out = {}
    for k in missions:
        t, v, h = data[k]
        vs, hs = fall(t, *start(data[k]), cda_m)
        e = 100 * (vs - v) / v
        out[k] = dict(t=t, v=v, h=h, v_model=vs, h_model=hs, max_err=float(np.max(np.abs(e))), end_err=float(e[-1]))
    return out
