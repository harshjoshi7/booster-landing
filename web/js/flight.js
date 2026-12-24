// Closed-loop landing: the plan flown by the 6-DOF booster, re-planned on the way down.
// Port of boosterlanding/flight.py; the reasoning behind each step is written there.
import { G0, P0, aero_trimmed, air, wind } from "./vehicle.js";
import { LIMITS, at, plan, zero_alpha } from "./planner.js";
import { axis_quaternion, body_aero, rk4, rot, rot_inv } from "./sixdof.js";

export const DT = 0.02;
const WN = 2.1, ZETA = 0.9, LEAD = 2 * ZETA / WN, KPH = 1.5, KDH = 2.4, KP = 0.35, KD = 1.2, RE_CALM = 6, T_FINAL = 2.5;
export const TRUTH = { wind: null, gust: 0, gust_seed: 0, drag: 1, normal: 1, thrust: 1, nav_pos: [0, 0, 0] };
const clip = (v, a, b) => Math.min(Math.max(v, a), b);

export class Gust {
  constructor(sigma, seed) { this.s = sigma; this.a = seed >>> 0; this.g = [0, 0]; }
  rand() {
    this.a = (this.a + 0x6D2B79F5) >>> 0;
    let t = this.a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  step(dt) {
    if (this.s <= 0) return this.g;
    const f = Math.exp(-dt / 3), r = Math.sqrt(-2 * Math.log(Math.max(this.rand(), 1e-12))) * this.s * Math.sqrt(1 - f * f), th = 2 * Math.PI * this.rand();
    return (this.g = [this.g[0] * f + r * Math.cos(th), this.g[1] * f + r * Math.sin(th)]);
  }
}

// The same plan, seen dt seconds later: a starting point for the next one.
export function shift(p, dt) {
  const Nb = p.xb.length - 1;
  if (p.xc && dt < p.tc) {
    const Nc = p.xc.length - 1, tc = p.tc - dt, c = [];
    for (let i = 0; i <= Nc; i++) c.push(at(p, dt + Math.min(tc * i / Nc, tc - 1e-9)));
    return { tc, tb: p.tb, xc: c.map((v) => v[0]), uc: c.map((v) => v[1]), xb: p.xb, ub: p.ub };
  }
  const e = dt - p.tc, tb = p.tb - e, b = [];
  for (let i = 0; i <= Nb; i++) b.push(at(p, p.tc + e + tb * i / Nb + 1e-9));
  return { tc: 0, tb, xc: null, uc: null, xb: b.map((v) => v[0]), ub: b.map((v) => v[1]) };
}

export class Flight {
  constructor(veh, x0, wnd = [0, 0], { lim = LIMITS, truth = {}, replan = true, first = null } = {}) {
    Object.assign(this, { veh, wnd, lim, replan, truth: { ...TRUTH, ...truth } });
    const z = zero_alpha(x0, wnd);
    this.s = [...x0.slice(0, 6), ...axis_quaternion(z[0], z[1]), 0, 0, 0, x0[6], 0, 0, 0, 0, 0];
    this.gust = new Gust(this.truth.gust, this.truth.gust_seed);
    this.plan = first || plan(veh, x0, wnd, { lim, b0: z });
    this.t = this.t_plan = 0;
    this.t_next = 1;
    this.burning = this.cut = false;
    this.m0 = x0[6];
    this.done = !this.plan.ok;
    this.result = null;
    this.replans = this.rejected = 0;
    this.t_ignite = null;
    this.cmd = { b: z, G: 0 };
    this.area = [0, 0, 0];
    this.air = [0, 0];
    this.rcs = [0, 0, 0];
  }
  seen() {
    const s = this.s, e = this.truth.nav_pos;
    return [s[0] + e[0], s[1] + e[1], s[2] + e[2], s[3], s[4], s[5], s[13]];
  }
  axis() { return rot(this.s.slice(6, 10), [1, 0, 0]); }

  guide() {
    const { veh, lim, s } = this;
    let tau = this.t - this.t_plan, p = this.plan;
    if (!this.burning && tau >= p.tc - veh.throttle_lag) {
      this.burning = true;
      this.t_ignite = this.t;
      this.t_next = this.t + 0.8;
    }
    const go = p.tc + p.tb - tau;
    if (this.replan && this.t >= this.t_next - 1e-9 && (this.burning ? go > 2 : p.tc - tau > 1)) {
      this.t_next = this.t + (this.burning ? 0.5 : 1);
      const b = this.axis();
      const q = plan(veh, this.seen(), [...this.wnd, ...this.area], { lim, b0: [b[1], b[2]], guess: shift(p, tau), max_iter: 4, steady: this.burning, calm: RE_CALM });
      if (q.defect < 2e-3 && (q.xc === null) === this.burning && q.history.length) {
        this.plan = p = q;
        this.t_plan = this.t;
        tau = 0;
        this.replans++;
      } else this.rejected++;
    }
    const T = p.tc + p.tb;
    const [x, u] = at(p, Math.min(this.burning ? Math.max(tau, p.tc + 1e-9) : Math.min(tau, p.tc - 1e-9), T));
    const [, ul, bl] = at(p, Math.min(tau + LEAD, T));
    let by = bl ? ul[1] / ul[3] : ul[0], bz = bl ? ul[2] / ul[3] : ul[1];
    if (!this.burning) {
      this.cmd = { b: [by, bz], G: 0 };
      return;
    }
    const late = Math.max(tau - T, 0), n = this.seen();
    const ah = KPH * (x[0] - lim.v_touch * late - n[0]) + KDH * (x[3] - s[3]);
    const ay = KP * (x[1] - n[1]) + KD * (x[4] - s[4]), az = KP * (x[2] - n[2]) + KD * (x[5] - s[5]);
    const lo = veh.vac_level(veh.throttle_min), hi = veh.vac_level(1);
    let G = clip(u[3] + s[13] * ah, lo, hi);
    const [F, , qd, pa] = body_aero(veh, s, wind(s[0], this.wnd[0], this.wnd[1]));
    const stop = 2 * Math.max(n[0] - veh.cg(s[13]), 0.3) / Math.max(lim.v_touch - s[3], 0.5);
    if (Math.min(go, stop) < T_FINAL) {
      const b = this.axis(), base = Math.max(n[0] - veh.cg(s[13]) * b[0], 0.3);
      this.cut ||= base < 6 && s[3] > -0.7 * lim.v_touch;
      const up = G0 + (s[3] ** 2 - lim.v_touch ** 2) / (2 * base);
      G = clip((s[13] * up - rot(s.slice(6, 10), F)[0]) / b[0] + pa / P0 * veh.pAe, lo, hi);
    }
    const thrust = G - pa / P0 * veh.pAe, net = thrust - qd * veh.k1 * veh.S_lin;
    if (net > 0.3 * thrust) {
      const dy = s[13] * ay / net, dz = s[13] * az / net, r = Math.hypot(dy, dz), f = r > 0 ? Math.min(1, 0.1 / r) : 1;
      by += f * dy;
      bz += f * dz;
    }
    const r = Math.hypot(by, bz), f = r > 0 ? Math.min(1, Math.sin(lim.tilt) / r) : 1;
    this.cmd = { b: [by * f, bz * f], G };
  }

  learn(acc) {
    const s = this.s, [wy, wz] = wind(s[0], this.wnd[0], this.wnd[1]), w = [s[3], s[4] - wy, s[5] - wz], F = [0, 0, 0];
    aero_trimmed(this.veh, s[0], ...w, ...this.axis(), F);
    const q = 0.5 * air(s[0])[0] * (w[0] ** 2 + w[1] ** 2 + w[2] ** 2), f = DT / 2;
    for (let i = 0; i < 3; i++) this.area[i] += f * ((s[13] * (acc[i] + (i === 0 ? G0 : 0)) - F[i]) / q - this.area[i]);
  }

  control() {
    const { veh, s } = this, [by, bz] = this.cmd.b;
    const d = rot_inv(s.slice(6, 10), [Math.sqrt(Math.max(1 - by * by - bz * bz, 0)), by, bz]);
    const [Ix, Iy] = veh.inertia(s[13]), [, M, qd, p] = body_aero(veh, s, wind(s[0], this.wnd[0], this.wnd[1]));
    const need = [Iy * (WN * WN * -d[2] - 2 * ZETA * WN * s[11]) - M[1], Iy * (WN * WN * d[1] - 2 * ZETA * WN * s[12]) - M[2]];
    const cg = veh.cg(s[13]), A_f = (veh.x_fin - cg) * qd * veh.fin_area * veh.fin_slope * veh.fin_max + 1e-9;
    const A_g = Math.max(s[14] - p / P0 * veh.pAe, 0) * cg * Math.sin(veh.gimbal_max) + 1e-9, R = veh.rcs_torque;
    const out = [0, 0, 0, 0], rcs = [clip(-Ix * s[10], -R, R), 0, 0];
    need.forEach((Q, i) => {
      const ff = clip(Q / A_f, -1, 1);                  // fins first, then the engine, then the thrusters
      Q -= ff * A_f;
      const fg = clip(Q / A_g, -1, 1);
      Q -= fg * A_g;
      rcs[1 + i] = clip(Q, -R, R);
      if (i === 0) { out[1] = fg * veh.gimbal_max; out[3] = ff * veh.fin_max; }
      else { out[0] = -fg * veh.gimbal_max; out[2] = -ff * veh.fin_max; }
    });
    return [out, rcs];
  }

  step() {
    if (this.done) return;
    this.guide();
    const [out, rcs] = this.control(), { veh, s, truth } = this;
    let G = this.burning && !this.cut ? this.cmd.G : 0;
    if (s[13] <= veh.m_dry) G = 0;
    s[14] = G > 0 ? G + (s[14] - G) * Math.exp(-DT / veh.throttle_lag) : 0;
    [veh.gimbal_rate, veh.gimbal_rate, veh.fin_rate, veh.fin_rate].forEach((rate, i) => { s[15 + i] += clip(out[i] - s[15 + i], -rate * DT, rate * DT); });
    const w = wind(s[0], ...(truth.wind || this.wnd)), g = this.gust.step(DT);
    this.air = [w[0] + g[0], w[1] + g[1]];
    this.rcs = rcs;
    this.s = rk4(veh, s, DT, this.air, rcs, truth.normal, truth.drag, truth.thrust);
    this.t += DT;
    if (!this.burning) this.learn([0, 1, 2].map((i) => (this.s[3 + i] - s[3 + i]) / DT));
    const b = this.axis(), base = this.s[0] - veh.cg(this.s[13]) * b[0];
    if (base <= 0 || this.t > 200) this.finish(base, b);
  }

  finish(base, b) {
    const s = this.s, cg = this.veh.cg(s[13]), y = s[1] - cg * b[1], z = s[2] - cg * b[2];
    this.result = { t: this.t, miss: Math.hypot(y, z), y, z, v_down: -s[3], v_side: Math.hypot(s[4], s[5]), tilt: Math.acos(Math.min(b[0], 1)) * 180 / Math.PI,
      rate: Math.hypot(s[11], s[12]) * 180 / Math.PI, fuel: this.m0 - s[13], left: s[13] - this.veh.m_dry, replans: this.replans, rejected: this.rejected };
    this.done = true;
  }

  run() {
    while (!this.done) this.step();
    return this.result;
  }
}
