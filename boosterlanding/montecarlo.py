"""Landing scatter: many flights with errors the guidance does not know about.

Usage: python -m boosterlanding.montecarlo FIRST LAST   (appends to results/monte_carlo.csv, one row per flight)
Every flight has its own seed, so any row can be flown again on its own.
"""
import csv
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from .flight import Flight, Truth
from .vehicle import falcon

OUT = Path(__file__).parent.parent / "results" / "monte_carlo.csv"
NOMINAL = [10000.0, -1000.0, 0.0, -440.0, 40.0, 0.0, 27500.0]
# one standard deviation, unless the name says otherwise. These sizes are assumptions.
SPREAD = dict(position=150.0, height=100.0, speed_down=10.0, speed_side=5.0, mass=200.0,
              forecast_max=12.0, wind_error=2.0, gust=1.5, drag=0.05, normal=0.10, thrust=0.01, nav=1.0, nav_height=0.3)
# what counts as a good landing. Also assumptions: 17 m keeps an 18 m leg span on a 52 m wide deck.
GOOD = dict(miss=17.0, v_down=6.0, v_side=2.5, tilt=10.0)
FIELDS = ["seed", "ok", "good", "wind10", "wind_dir", "miss", "y", "z", "v_down", "v_side", "tilt", "rate", "fuel", "left", "planned", "t", "replans", "rejected"]


def draw(seed):
    r, s = np.random.default_rng(1000 + seed), SPREAD
    x0 = np.array(NOMINAL) + r.normal(size=7) * [s["height"], s["position"], s["position"], s["speed_down"], s["speed_side"], s["speed_side"], s["mass"]]
    w, th = r.uniform(0, s["forecast_max"]), r.uniform(-math.pi, math.pi)
    true = np.array([w * math.cos(th), w * math.sin(th)]) + r.normal(size=2) * s["wind_error"]
    n = r.normal(size=6)
    truth = Truth(wind=(float(np.hypot(*true)), float(math.atan2(true[1], true[0]))), gust=s["gust"], gust_seed=seed,
                  drag=1 + s["drag"] * n[0], normal=1 + s["normal"] * n[1], thrust=1 + s["thrust"] * n[2],
                  nav_pos=(s["nav_height"] * float(n[3]), s["nav"] * float(n[4]), s["nav"] * float(n[5])))
    return x0, (w, th), truth


def fly(seed):
    x0, wnd, truth = draw(seed)
    f = Flight(falcon(), x0, wnd, truth=truth)
    planned = f.plan.fuel
    r = f.run() or {}
    good = bool(r) and all(r[k] <= v for k, v in GOOD.items())
    return dict(seed=seed, ok=int(bool(r)), good=int(good), wind10=round(wnd[0], 3), wind_dir=round(wnd[1], 4), planned=round(planned, 1),
                **{k: round(float(v), 3) for k, v in r.items()})


def summary(rows):
    a = lambda k: np.array([float(r[k]) for r in rows if int(r["ok"])])
    return dict(flights=len(rows), flown=sum(int(r["ok"]) for r in rows), good=sum(int(r["good"]) for r in rows),
                **{f"{k}_{n}": float(np.percentile(a(k), q)) for k in ("miss", "v_down", "v_side", "tilt", "fuel") for n, q in (("median", 50), ("p95", 95), ("max", 100))})


def read():
    with open(OUT) as f:
        return sorted(csv.DictReader(f), key=lambda r: int(r["seed"]))


if __name__ == "__main__":
    a, b = int(sys.argv[1]), int(sys.argv[2])
    new = not OUT.exists()
    with open(OUT, "a", newline="") as fh, Pool() as pool:
        w = csv.DictWriter(fh, FIELDS)
        if new:
            w.writeheader()
        for row in pool.imap_unordered(fly, range(a, b)):
            w.writerow(row)
            fh.flush()
    print(summary(read()))
