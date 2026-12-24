// "Land your own rocket": turns a two-stage design from the rocket-engine-sizing project into a booster this
// simulator can land, and works out what keeping landing propellant costs in payload.
import { FLUID, G0, Tables, design } from "../vendor/rocket-sizing/rocket.js";
import { Vehicle } from "./vehicle.js";

export const loadTables = (json) => new Tables(json);
const pairOf = (e) => Object.keys(FLUID).find((k) => FLUID[k][0] === e.fuel && FLUID[k][1] === e.oxidiser);
const EXTRA_LENGTH = 4;                                // m, engine bay and interstage; an assumption

// cfg: the sizing project's configuration (configs/two_stage_hydrolox.json). engines: how many equal engines share the
// stage-1 thrust; one of them does the landing burn.
export function ownBooster(tb, cfg, engines, throttle_min = 0.57) {
  for (const k of ["upper_engine", "booster_engine", "cycle", "staging", "tanks"])
    if (!cfg?.[k]) throw new Error(`this file has no "${k}" section, so it is not a rocket-engine-sizing configuration`);
  const upper = { ...cfg.upper_engine, pair: pairOf(cfg.upper_engine) }, booster = { ...cfg.booster_engine, pair: pairOf(cfg.booster_engine) };
  if (!upper.pair || !booster.pair) throw new Error("this file uses a propellant pair the sizing tables do not cover");
  const d = design(tb, { upper, booster, cycle: cfg.cycle, staging: cfg.staging, tanks: cfg.tanks });
  const s1 = d.staging.stages[0], lo = d.lo, share = lo.sizing.mdot / lo.mdotTotal, r = cfg.tanks.radius;
  const length = d.boosterTanks.ox.length + d.boosterTanks.fuel.length + EXTRA_LENGTH, k = length / 41.2, S = (r / 1.83) ** 2;
  const veh = new Vehicle({
    name: "Your rocket", m_dry: s1.m_struct, length, diameter: 2 * r, isp_sl: lo.Isp_SL * share, isp_vac: lo.Isp_vac * share,
    T_sl: booster.F_vac / engines * lo.Isp_SL / lo.Isp_vac, throttle_min, x_base: 1.5 * k, x_prop: 8 * k, x_cp: 4 * k, fin_area: 5 * S,
    rcs_torque: 30e3 * s1.m_struct / 22200 * k, legs_span: 18 * r / 1.83,
  });
  return { veh, design: d, engines };
}

// Thrust over weight at the lowest throttle setting, almost empty. Above 1 the rocket cannot hover.
export const thrustToWeight = (veh) => veh.throttle_min * veh.n_burn * veh.T_sl / (1.05 * veh.m_dry * G0);

// Payload to the same total delta-v when stage 1 must keep `kept` kg of its propellant.
export function payloadWithReserve(d, kept) {
  const [a, b] = d.staging.stages, c1 = a.Isp * G0, c2 = b.Isp * G0, want = a.dv + b.dv;
  const dv = (p) => c1 * Math.log((p + b.m_stage + a.m_stage) / (p + b.m_stage + a.m_struct + kept)) + c2 * Math.log((p + b.m_stage) / (p + b.m_struct));
  if (dv(0) < want) return 0;
  let lo = 0, hi = a.m_above - b.m_stage;
  for (let i = 0; i < 60; i++) {
    const p = 0.5 * (lo + hi);
    if (dv(p) > want) lo = p; else hi = p;
  }
  return lo;
}
