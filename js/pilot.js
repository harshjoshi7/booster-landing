// The flight with a person at the controls. Same 6-DOF booster, wind and gusts as the computer's landing; only guide() differs.
//   help = true:  the computer steers and sets the throttle, the player picks the moment to light the engine
//   help = false: from engine start, or from the first touch of the stick, the player also steers, and holds the throttle
//                 up or lets it drop to its lowest setting
import { G0, P0, aero_trimmed, air, wind } from "./vehicle.js";
import { alpha_limit, zero_alpha } from "./planner.js";
import { DT, Flight } from "./flight.js";
import { axis_quaternion, body_aero, rot } from "./sixdof.js";

const RAD = Math.PI / 180, clip = (v, a, b) => Math.min(Math.max(v, a), b);
export const LEAD = 11;                                // s of fall before the moment the computer lights the engine
export const STARTS = 3;                               // engine starts on board (assumption)
const V_TOUCH = 1.5, LEAN = 20 * RAD, SIDE = 9;        // m/s at touchdown; steepest lean; strongest sideways push in m/s2

export const trueWind = ([w, a], s) => {               // the forecast plus the part it missed, as in service.js
  const x = w * Math.cos(a) - s * Math.sin(a), y = w * Math.sin(a) + s * Math.cos(a);
  return [Math.hypot(x, y), Math.atan2(y, x)];
};

// How far the booster still falls if the engine is lit now and held at this level.
export function stopping(veh, h, v, m, level) {
  let drop = 0.18 * Math.max(v, 0);
  const G = veh.vac_level(level), flow = G / veh.c;
  for (let i = 0; i < 400 && v > V_TOUCH; i++) {
    const [, p] = air(Math.max(h - drop, 0)), F = [0, 0, 0];
    aero_trimmed(veh, Math.max(h - drop, 0), -v, 0, 0, 1, 0, 0, F);
    const a = (G - p / P0 * veh.pAe + F[0]) / m - G0;
    if (a <= 0.05) return 1e5;
    v -= a * 0.1;
    drop += Math.max(v, 0) * 0.1;
    m = Math.max(m - flow * 0.1, veh.m_dry);
  }
  return drop;
}

export class Pilot extends Flight {
  // rival: the computer's flight, with at(t) and ignite. The player takes over LEAD seconds before its engine start.
  constructor(veh, rival, wnd, surprise, help) {
    const t0 = Math.max(rival.ignite - LEAD, 0), s = rival.state(t0);
    super(veh, [s[0], s[1], s[2], s[3], s[4], s[5], s[13]], wnd, { replan: false, first: { ok: true, tc: 1e9, tb: 0 }, truth: { wind: trueWind(wnd, surprise), gust: surprise / 3, gust_seed: 2 } });
    Object.assign(this, { rival, help, s, t: t0, m0: rival.state(0)[13], starts: STARTS, ignitions: [], took: false, level: 1, input: { full: false, x: 0, y: 0 }, window: null, tick: 0 });
    const n = Math.hypot(...s.slice(6, 10));
    for (let i = 6; i < 10; i++) s[i] /= n;
    this.look();
  }
  get base() { return this.s[0] - this.veh.cg(this.s[13]) * this.axis()[0]; }

  // latest: metres needed at full thrust. earliest: metres needed at the lowest throttle. Between the two the engine can stop at the deck.
  look() {
    const { veh, s } = this, v = -s[3];
    this.window = { h: this.base, latest: stopping(veh, s[0], v, s[13], 1), earliest: stopping(veh, s[0], v, s[13], veh.throttle_min) };
    this.window.x = (this.window.h - this.window.latest) / Math.max(this.window.earliest - this.window.latest, 1);
  }
  // throttle that stops the booster just above the deck, found by halving; the thrust has to grow as the drag fades
  aim() {
    let a = this.veh.throttle_min, b = 1;
    const s = this.s, h = Math.max(this.base - 1, 0.1) * 0.99;
    for (let i = 0; i < 7; i++) { const m = (a + b) / 2; if (stopping(this.veh, s[0], -s[3], s[13], m) > h) a = m; else b = m; }
    this.level = b;
  }
  light() {
    if (this.burning || this.done || !this.starts || this.s[13] <= this.veh.m_dry) return false;
    this.look();
    this.starts--;
    this.burning = true;
    if (!this.help) this.took = true;
    this.aim();
    this.ignitions.push({ t: this.t, ...this.window });
    this.t_ignite ??= this.t;
    return true;
  }
  stop() { if (this.burning) { this.burning = false; this.stopped = { t: this.t, h: this.base }; } }

  // lean needed for a sideways acceleration (y, z): the thrust pushes one way and the air on the long body the other
  lean(ay, az, G) {
    const { veh, s } = this, z = zero_alpha(s.slice(0, 6), this.truth.wind), w = wind(s[0], ...this.truth.wind);
    const V2 = s[3] ** 2 + (s[4] - w[0]) ** 2 + (s[5] - w[1]) ** 2, [rho, p] = air(s[0]), q = 0.5 * rho * V2;
    const T = G > 0 ? G - p / P0 * veh.pAe : 0, N = q * veh.k1 * veh.S_lin, D = q * veh.cda[0], net = T - N;
    if (Math.abs(net) < 0.25 * Math.max(T, N)) return z;           // the two cancel: leaning does nothing here
    const most = alpha_limit(s, this.truth.wind, Math.sin(8 * RAD), 2);
    let y = (s[13] * ay - (N + D) * z[0]) / net - z[0], x = (s[13] * az - (N + D) * z[1]) / net - z[1];
    const r = Math.hypot(y, x), f = r > most ? most / r : 1;
    const b = [z[0] + f * y, z[1] + f * x], l = Math.hypot(...b), k = l > Math.sin(LEAN) ? Math.sin(LEAN) / l : 1;
    return [b[0] * k, b[1] * k];
  }

  guide() {
    const { veh, s, input } = this, h = Math.max(this.base, 0.3);
    if (this.tick++ % 5 === 0) { this.look(); if (this.burning && this.help) this.aim(); }
    if (!this.help && (input.x || input.y)) this.took = true;
    const lo = veh.vac_level(veh.throttle_min), hi = veh.vac_level(1);
    let G = 0;
    if (this.burning) {
      if (this.help) {
        const [F, , , p] = body_aero(veh, s, wind(s[0], ...this.truth.wind));
        if (h > 40) G = veh.vac_level(this.level);
        else G = clip((s[13] * (G0 + (s[3] ** 2 - V_TOUCH ** 2) / (2 * h)) - rot(s.slice(6, 10), F)[0]) / this.axis()[0] + p / P0 * veh.pAe, lo, hi);
      } else G = input.full ? hi : lo;
      if (s[3] > (this.help && h < 6 ? -0.7 * V_TOUCH : 0.5)) { this.stop(); G = 0; }      // it cannot hover: once it stops falling, the engine goes off
    }
    let ay, az;
    if (!this.took) {
      if (!this.ignitions.length && this.t < this.rival.ignite) {  // still on the computer's way down
        const b = rot(this.rival.state(this.t + 0.8).slice(6, 10), [1, 0, 0]);
        this.cmd = { b: [b[1], b[2]], G: 0 };
        return;
      }
      const go = Math.max(2 * h / Math.max(-s[3] + (this.burning ? V_TOUCH : -s[3]), 2), 3.5);   // the floor keeps the last seconds calm
      ay = -6 * s[1] / go ** 2 - 4 * s[4] / go;
      az = -6 * s[2] / go ** 2 - 4 * s[5] / go;
      if (h < 22) { ay = -1.1 * s[4]; az = -1.1 * s[5]; }
    } else {
      const top = clip(0.09 * h, 5, 45);                           // the stick asks for a sideways speed, let go and it stops
      ay = 0.7 * (input.y * top - s[4]);
      az = 0.7 * (input.x * top - s[5]);
    }
    const r = Math.hypot(ay, az), f = r > SIDE ? SIDE / r : 1;
    let b = this.lean(ay * f, az * f, this.burning ? Math.max(G, lo) : 0);
    const flat = clip((h - 4) / 25, 0.12, 1);                      // stand up straight for the last metres
    b = b.map((v) => clip(v, -Math.sin(LEAN) * flat, Math.sin(LEAN) * flat));
    this.cmd = { b, G };
  }
  // where it would come down if it kept its present sideways speed
  drift() {
    const s = this.s, h = Math.max(this.base, 0), go = this.burning ? 2 * h / Math.max(-s[3] + V_TOUCH, 2) : h / Math.max(-s[3], 5) * 1.35;
    return [s[1] + s[4] * go * (this.burning ? 0.6 : 0.75), s[2] + s[5] * go * (this.burning ? 0.6 : 0.75)];
  }
}

// Frames of a stored or a flown landing. rows: t, the 19 states, burning, replans.
export function track(rows, stride, veh, extra = {}) {
  const n = () => rows.length / stride;
  const full = veh.vac_level(1);
  const row = (i) => Array.from(rows.slice(i * stride, (i + 1) * stride));
  const state = (t) => {
    let a = 0, b = n() - 1;
    if (t <= rows[0]) return row(0).slice(1, 20);
    if (t >= rows[b * stride]) return row(b).slice(1, 20);
    while (b - a > 1) { const m = (a + b) >> 1; if (rows[m * stride] <= t) a = m; else b = m; }
    const p = row(a), q = row(b), f = (t - p[0]) / (q[0] - p[0]);
    return p.slice(1, 20).map((v, i) => v + f * (q[i + 1] - v));
  };
  const frame = (s, t, burning) => ({ t, x: s[0], y: s[1], z: s[2], v: [s[3], s[4], s[5]], q: s.slice(6, 10), m: s[13], cg: veh.cg(s[13]), level: s[14] / full, gimbal: [s[15], s[16]], fin: [s[17], s[18]], burning });
  return { ...extra, rows, state, get n() { return n(); }, get start() { return rows[0]; }, get end() { return rows[(n() - 1) * stride]; },
    frame(i) { const r = row(i); return frame(r.slice(1, 20), r[0], r[20] > 0 && r[15] > 0); },
    at(t) { const s = state(t); return frame(s, Math.min(Math.max(t, rows[0]), this.end), t >= this.ignite && t < this.end && s[14] > 0); } };
}

export const HALF = { ship: [28, 25], pad: [42, 42] };             // half sizes of the deck and the pad along y and z, m
// Marks for a landing: what happened, and up to three stars.
export function judge(r, site, help, rival) {
  const on = site === "pad" ? r.miss < HALF.pad[0] : Math.abs(r.y) < HALF.ship[0] && Math.abs(r.z) < HALF.ship[1];
  const why = !on ? (site === "pad" ? "grass" : "sea") : r.v_down > 6 ? "hard" : r.v_side > 4 ? "slide" : r.tilt > 12 ? "tip" : null;
  const landed = !why;
  return { on, why, landed, stars: [landed, landed && !help && r.miss < 8.5, landed && r.fuel <= rival.fuel * 1.05] };
}
