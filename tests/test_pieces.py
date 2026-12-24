import json
from pathlib import Path

import numpy as np

from boosterlanding.atmosphere import air, wind
from boosterlanding.flight import Flight, Gust, shift
from boosterlanding.planner import Limits, alpha_limit, at, plan, zero_alpha
from boosterlanding.sixdof import air1, axis_quaternion, rot, rot_inv
from boosterlanding.vehicle import falcon

X0, WIND = np.array([10000.0, -1000, 100, -440, 40, 0, 27500]), (6.0, 0.8)


def test_standard_atmosphere():
    # US Standard Atmosphere 1976 tables: 0, 11 and 20 km
    for h, rho, p in ((0, 1.2250, 101325), (11000, 0.36392, 22632), (20000, 0.08803, 5474.9)):
        assert np.allclose(air(h)[:2], (rho, p), rtol=5e-4)
        assert np.allclose(air1(h), air(h), rtol=1e-6)


def test_wind_profile():
    assert np.isclose(np.hypot(*wind(10.0, 7.0, 1.0)), 7.0)
    assert np.isclose(np.hypot(*wind(5000.0, 7.0, 1.0)), 7.0 * 100 ** (1 / 7))


def test_rotation_round_trip():
    q = axis_quaternion(0.2, -0.1)
    v = (0.3, -1.0, 2.0)
    assert np.allclose(rot_inv(q, rot(q, v)), v)


def test_plan_respects_every_limit():
    v, lim = falcon(), Limits()
    p = plan(v, X0, WIND, lim, b0=zero_alpha(X0, WIND))
    assert p.ok
    G = p.ub[:, 3]
    assert G.min() > v.vac_level(v.throttle_min) - 10 and G.max() < v.vac_level(lim.throttle_max) + 10
    b = p.ub[:, 1:3] / G[:, None]
    assert np.hypot(*b.T).max() < np.sin(lim.tilt) + 1e-4
    assert np.abs(np.linalg.norm(p.ub[:, :3], axis=1) / G - 1).max() < 1e-4         # the relaxation is exact
    sa = np.sin(lim.alpha)
    for x, u in zip(p.xc, p.uc):
        assert np.linalg.norm(u - zero_alpha(x, WIND)) < alpha_limit(x, WIND, sa, 2 * sa) + 3e-3
    assert np.allclose(p.xb[-1, 1:6], [0, 0, -lim.v_touch, 0, 0], atol=1e-3)


def test_says_no_when_there_is_no_landing():
    far = np.array([10000.0, -9000, 0, -440, 0, 0, 27500])
    assert not plan(falcon(), far, (0.0, 0.0), b0=zero_alpha(far, (0.0, 0.0))).ok
    empty = np.array([10000.0, -1000, 0, -440, 40, 0, 23000])
    assert not plan(falcon(), empty, (0.0, 0.0), b0=zero_alpha(empty, (0.0, 0.0))).ok


def test_shifted_plan_is_the_same_path():
    v = falcon()
    p = plan(v, X0, WIND, b0=zero_alpha(X0, WIND))
    for dt in (3.0, p.tc + 2.0):
        q = shift(p, dt)
        # resampled onto other nodes, so not identical: it is only the starting guess for the next plan
        assert np.linalg.norm(at(q, 1.5)[0][:3] - at(p, dt + 1.5)[0][:3]) < 3.0


def test_flight_lands_softly_and_burns_only_what_it_carries():
    f = Flight(falcon(), X0, WIND)
    r = f.run()
    assert r["miss"] < 5 and r["v_down"] < 4 and r["tilt"] < 6
    assert np.isclose(r["fuel"] + r["left"], X0[6] - f.veh.m_dry)


def test_gusts_have_the_size_asked_for():
    g = Gust(2.0, 5)
    y = np.array([g.step(0.5) for _ in range(40000)])
    assert np.allclose(y.std(axis=0), 2.0, rtol=0.05) and np.abs(y.mean(axis=0)).max() < 0.15


def test_browser_uses_the_same_numbers():
    js = (Path(__file__).parent.parent / "web" / "js").joinpath
    from boosterlanding import flight, planner
    p, f, v = js("planner.js").read_text(), js("flight.js").read_text(), js("vehicle.js").read_text()
    assert f"ALPHA: {planner.W_ALPHA:g}, LEVEL: {planner.W_LEVEL:g}, MISS: {planner.W_MISS:g}, OVER: {planner.W_OVER:g}, TILT: {planner.W_TILT:g}" in p
    assert f"WN = {flight.WN}, ZETA = {flight.ZETA}" in f and f"RE_CALM = {flight.RE_CALM:g}, T_FINAL = {flight.T_FINAL}" in f
    assert "m_dry: 22200, length: 41.2, diameter: 3.66, T_sl: 845e3, isp_sl: 282, isp_vac: 311" in v
    assert json.loads((Path(__file__).parent / "js" / "cases.json").read_text())["plans"]
