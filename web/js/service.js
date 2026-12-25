// Runs the planner and the 6-DOF flight. One request in, several answers out:
// the plan, then the flight, or the reason there is no landing and what would allow one.
import { loadSolver } from "./conic.js";
import { Vehicle } from "./vehicle.js";
import { LIMITS, alpha_limit, plan, zero_alpha } from "./planner.js";
import { Flight } from "./flight.js";
import { loadTables, ownBooster, payloadWithReserve, thrustToWeight } from "./own.js";

let ready = null, tables = null, latest = 0;
const pause = () => new Promise((r) => setTimeout(r));

// Which limits the plan is resting on, node by node.
function inPlay(p, veh, lim, wnd) {
  const out = [], hi = veh.vac_level(lim.throttle_max), lo = veh.vac_level(veh.throttle_min), sa = Math.sin(lim.alpha);
  const nodes = [...(p.xc || []).map((x, k) => [p.tc * k / (p.xc.length - 1), x, p.uc[k], null]),
    ...p.xb.map((x, k) => [p.tc + p.tb * k / (p.xb.length - 1), x, [p.ub[k][1] / p.ub[k][3], p.ub[k][2] / p.ub[k][3]], p.ub[k][3]])];
  nodes.forEach(([t, x, b, G], i) => {
    const z = zero_alpha(x, wnd), a = Math.hypot(b[0] - z[0], b[1] - z[1]), most = alpha_limit(x, wnd, sa, G === null ? 2 * sa : 0.5), n = nodes[i + 1];
    const turn = n && n[0] > t ? Math.hypot(n[2][0] - b[0], n[2][1] - b[1]) / (n[0] - t) : 0;
    out.push({ t, full: G !== null && G > 0.995 * hi, low: G !== null && G < 1.005 * lo, tilt: G !== null && Math.hypot(b[0], b[1]) > 0.98 * Math.sin(lim.tilt),
      air: most < 0.5 && a > 0.98 * most, turn: turn > 0.97 * lim.turn });
  });
  return out;
}

export async function makeVehicle(r) {
  if (r.rocket !== "own") return [new Vehicle({ throttle_min: r.throttle }), null];
  tables ||= loadTables(await (await fetch(new URL("../vendor/rocket-sizing/tables.json", import.meta.url))).json());
  const own = ownBooster(tables, r.cfg, r.engines, r.throttle);
  return [own.veh, own];
}

async function serve(r, post) {
  await (ready ||= loadSolver());
  const say = (kind, data) => post({ id: r.id, kind, ...data });
  let veh, own;
  try {
    [veh, own] = await makeVehicle(r);
  } catch (e) {
    return say("error", { message: e.message });
  }
  const lim = { ...LIMITS, tilt: r.tilt }, m = veh.m_dry + r.propellant * (own ? veh.m_dry / 22200 : 1), wnd = r.wind;
  const start = (o) => [o.height, o.along, o.across, -440, 40, 0, o.mass], x0 = start({ ...r, mass: m }), go = (v, x, l) => plan(v, x, wnd, { lim: l, b0: zero_alpha(x, wnd) });
  const p = go(veh, x0, lim);
  if (latest !== r.id) return;
  const look = { m_dry: veh.m_dry, length: veh.length, diameter: veh.diameter, legs_span: veh.legs_span, engines: own ? own.engines : 9, x_prop: veh.x_prop, x_base: veh.x_base };
  const extra = { look, mass: m, tw: thrustToWeight(veh), own: own && { payload: r.cfg.staging.payload, left: payloadWithReserve(own.design, p.ok ? p.fuel : 0) } };
  say("plan", { plan: { ...p, history: null }, limits: p.ok ? inPlay(p, veh, lim, wnd) : [], ...extra });
  if (!p.ok) {
    // try one change at a time and report the ones that make a landing possible
    const fixes = [];
    const tries = [
      ["start half as far from the pad", () => go(veh, start({ ...r, along: r.along / 2, across: r.across / 2, mass: m }), lim)],
      ["carry more propellant", () => go(veh, start({ ...r, mass: m + 0.12 * veh.m_dry }), lim)],
      ["allow 10° more tilt", () => go(veh, x0, { ...lim, tilt: lim.tilt + 0.1745 })],
      ["halve the wind", () => plan(veh, x0, [wnd[0] / 2, wnd[1]], { lim, b0: zero_alpha(x0, [wnd[0] / 2, wnd[1]]) })],
    ];
    for (const [name, run] of tries) {
      await pause();
      if (latest !== r.id) return;
      if (run().ok) fixes.push(name);
    }
    return say("nolanding", { fixes });
  }
  // the real wind differs from the forecast by the "surprise", at right angles to it, plus gusts a third that size
  const s = r.surprise, a = wnd[1], w = [wnd[0] * Math.cos(a) - s * Math.sin(a), wnd[0] * Math.sin(a) + s * Math.cos(a)];
  const f = new Flight(veh, x0, wnd, { lim, first: p, truth: { wind: [Math.hypot(...w), Math.atan2(w[1], w[0])], gust: s / 3, gust_seed: 1 } });
  const rows = [], keep = () => rows.push(f.t, ...f.s, f.burning && !f.cut ? 1 : 0, f.replans);
  keep();
  for (let i = 1; !f.done; i++) {
    f.step();
    keep();
    if (i % 100 === 0) {
      await pause();
      if (latest !== r.id) return;
      say("progress", { share: Math.min(f.t / (p.tc + p.tb), 1) });
    }
  }
  const frames = new Float32Array(rows);
  post({ id: r.id, kind: "flight", frames, stride: 22, result: f.result, ignite: f.t_ignite, cg: [veh.cg(m), veh.cg(m - f.result.fuel)] }, [frames.buffer]);
}

// Start a request. post(message, transfer) receives the answers. A newer request cancels an older one.
export function request(r, post) {
  latest = r.id;
  serve(r, post).catch((err) => post({ id: r.id, kind: "error", engine: true, message: String(err?.message || err) }));
}
