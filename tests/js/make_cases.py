"""Write the Python answers that the browser code is checked against: python tests/js/make_cases.py"""
import json
from pathlib import Path

from boosterlanding.flight import Flight, Truth
from boosterlanding.planner import plan, zero_alpha
from boosterlanding.vehicle import falcon

START = ([10000, -1000, 100, -440, 40, 0, 27500], [10000, -900, -300, -440, 45, 0, 27500], [10000, -1200, 100, -440, 60, 0, 27500],
         [10000, -3500, 100, -440, 60, 0, 27500], [10000, -1000, 100, -440, 40, 0, 24500], [10000, -7000, 0, -440, 0, 0, 27500])
WIND = ((0.0, 0.0), (8.0, 1.2), (15.0, 1.5), (0.0, 0.0), (5.0, -2.0), (0.0, 0.0))
TRUTHS = (dict(), dict(wind=(10.0, 1.0), gust=1.5, gust_seed=7, drag=1.05, normal=0.93, thrust=0.99, nav_pos=(0.3, 1.0, -1.0)))

if __name__ == "__main__":
    v, plans, flights = falcon(), [], []
    for x0, w in zip(START, WIND):
        p = plan(v, x0, w, b0=zero_alpha(x0, w))
        plans.append(dict(x0=x0, wind=w, ok=p.ok, fuel=p.fuel, tc=p.tc, tb=p.tb))
    for x0, w, t in zip(START, WIND, TRUTHS):
        flights.append(dict(x0=x0, wind=w, truth=t, result={k: float(r) for k, r in Flight(v, x0, w, truth=Truth(**t)).run().items()}))
    Path(__file__).with_name("cases.json").write_text(json.dumps(dict(plans=plans, flights=flights), indent=1))
