// Fuel-optimal landing plan with drag and wind, by successive convexification.
// Port of boosterlanding/planner.py: same variables, same constraints, same steps. Comments there explain the method.
import { Conic } from "./conic.js";
import { G0, P0, aero_trimmed, air, wind } from "./vehicle.js";

const SX = [1000, 1000, 1000, 100, 100, 100, 1000], SF = 0.1, SB = 1e5, ST = 10;
export const W = { ALPHA: 0.5, LEVEL: 12, MISS: 50, OVER: 2, TILT: 0.15 };
const Q_REF = 30e3, FALL_MAX = 2, SUB = 4, RAD = Math.PI / 180;
const HV = [0, 3, 4, 5];                               // height and velocity: what the air depends on

export const LIMITS = { throttle_max: 0.8, throttle_min: null, tilt: 20 * RAD, alpha: 8 * RAD, turn: 5 * RAD, v_touch: 1.5, aero: true };

const F = [0, 0, 0];
function rates(veh, x, u, burn, wnd, aero, out) {
  const h = x[0], m = x[6];
  let b0, b1, b2, f0 = 0, f1 = 0, f2 = 0, md = 0;
  if (burn) {
    const G = u[3], n = Math.sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2] + 1e-6);
    b0 = u[0] / n; b1 = u[1] / n; b2 = u[2] / n;
    const k = aero ? 1 - air(h)[1] / P0 * veh.pAe / G : 1;
    f0 = u[0] * k; f1 = u[1] * k; f2 = u[2] * k;
    md = -G / veh.c;
  } else {
    b0 = Math.sqrt(Math.max(1 - u[0] * u[0] - u[1] * u[1], 0)); b1 = u[0]; b2 = u[1];
  }
  if (aero) {
    const [wy, wz] = wind(h, wnd[0], wnd[1]);
    const q = aero_trimmed(veh, h, x[3], x[4] - wy, x[5] - wz, b0, b1, b2, F);
    f0 += F[0]; f1 += F[1]; f2 += F[2];
    if (wnd.length > 2) {
      const qq = q - 0.5 * air(h)[0] * 1e-6;
      f0 += qq * wnd[2]; f1 += qq * wnd[3]; f2 += qq * wnd[4];
    }
  }
  out[0] = x[3]; out[1] = x[4]; out[2] = x[5];
  out[3] = f0 / m - G0; out[4] = f1 / m; out[5] = f2 / m;
  out[6] = md;
}

const K = [0, 1, 2, 3].map(() => new Float64Array(7)), Y = new Float64Array(7), UU = new Float64Array(4);
export function shoot(veh, x0, u0, u1, dt, burn, wnd, aero) {
  const x = Float64Array.from(x0), d = dt / SUB, nu = u0.length;
  const mix = (s) => { for (let j = 0; j < nu; j++) UU[j] = u0[j] + (u1[j] - u0[j]) * s; return UU; };
  const go = (k, h) => { for (let j = 0; j < 7; j++) Y[j] = x[j] + h * k[j]; return Y; };
  for (let i = 0; i < SUB; i++) {
    rates(veh, x, mix(i / SUB), burn, wnd, aero, K[0]);
    rates(veh, go(K[0], d / 2), mix((i + 0.5) / SUB), burn, wnd, aero, K[1]);
    rates(veh, go(K[1], d / 2), UU, burn, wnd, aero, K[2]);
    rates(veh, go(K[2], d), mix((i + 1) / SUB), burn, wnd, aero, K[3]);
    for (let j = 0; j < 7; j++) x[j] += d / 6 * (K[0][j] + 2 * K[1][j] + 2 * K[2][j] + K[3][j]);
  }
  return x;
}

function linearise(veh, X, U, dt, burn, wnd, aero) {
  const N = X.length - 1, nu = U[0].length, SU = burn ? SB : SF, nv = 7 + 2 * nu + 1, eps = 1e-5, ends = [], jac = [];
  for (let k = 0; k < N; k++) {
    const f = shoot(veh, X[k], U[k], U[k + 1], dt, burn, wnd, aero), J = [];
    for (let j = 0; j < nv; j++) {
      const x = Float64Array.from(X[k]), a = Float64Array.from(U[k]), b = Float64Array.from(U[k + 1]);
      let d = dt;
      if (j < 7) x[j] += eps * SX[j];
      else if (j < 7 + nu) a[j - 7] += eps * SU;
      else if (j < 7 + 2 * nu) b[j - 7 - nu] += eps * SU;
      else d += eps * ST / N;
      const g = shoot(veh, x, a, b, d, burn, wnd, aero);
      for (let i = 0; i < 7; i++) g[i] = (g[i] - f[i]) / eps / SX[i];
      J.push(g);                                       // J[column][row]
    }
    ends.push(f);
    jac.push(J);
  }
  return [ends, jac];
}

export function zero_alpha(x, wnd) {
  const [wy, wz] = wind(x[0], wnd[0], wnd[1]), a = x[4] - wy, b = x[5] - wz, n = Math.sqrt(x[3] * x[3] + a * a + b * b);
  return [-a / n, -b / n];
}

export function alpha_limit(x, wnd, sa, most = 0.5) {
  const [wy, wz] = wind(x[0], wnd[0], wnd[1]);
  const q = 0.5 * air(x[0])[0] * (x[3] ** 2 + (x[4] - wy) ** 2 + (x[5] - wz) ** 2);
  return Math.min(most, sa * Math.max(1, Q_REF / Math.max(q, 1)));
}

function slopes(f, x) {                                // derivative of f(x) with respect to scaled height and velocity
  const z = f(x);
  return [z, HV.map((j) => {
    const y = Float64Array.from(x);
    y[j] += 1e-4 * SX[j];
    const g = f(y);
    return Array.isArray(z) ? g.map((v, i) => (v - z[i]) / 1e-4) : (g - z) / 1e-4;
  })];
}

const resample = (A, s) => {
  const k = Math.min(Math.floor(s), A.length - 2), f = s - k;
  return Float64Array.from(A[k], (v, j) => v + (A[k + 1][j] - v) * f);
};

function first_guess(veh, x0, wnd, lim, h_end, G, Nc, Nb, burning, lean) {
  const fall = (tc) => {
    let x = Float64Array.from(x0);
    const X = [x], U = [zero_alpha(x, wnd)];
    for (let k = 0; k < Nc; k++) {
      x = shoot(veh, x, U[k], U[k], tc / Nc, false, wnd, lim.aero);
      const z = zero_alpha(x, wnd), s = (k + 1) / Nc;
      X.push(x);
      U.push([z[0] + s * lean[0], z[1] + s * lean[1]]);
    }
    return [X, U];
  };
  const brake = (x, g) => {
    const X = [x];
    while (x[3] < -2 && X.length < 1500 && x[6] > 0.3 * veh.m_dry) {
      const n = Math.hypot(x[3], x[4], x[5]), u = [-g * x[3] / n, -g * x[4] / n, -g * x[5] / n, g];
      x = shoot(veh, x, u, u, 0.1, true, wnd, lim.aero);
      X.push(x);
    }
    return X;
  };
  const last = (A) => A[A.length - 1];
  let tc = 0, Xc = null, Uc = null, Xs, g = G;
  if (burning) {
    let lo = veh.vac_level(lim.throttle_min || veh.throttle_min), hi = G;
    for (let i = 0; i < 12; i++) {
      g = 0.5 * (lo + hi);
      if (last(brake(x0, g))[0] > h_end) hi = g; else lo = g;
    }
    Xs = brake(x0, g);
  } else {
    let lo = 0, hi = 1;
    while (last(fall(hi)[0])[0] > h_end && hi < 200) hi *= 1.5;
    for (let i = 0; i < 18; i++) {
      tc = 0.5 * (lo + hi);
      if (last(brake(last(fall(tc)[0]), G))[0] > h_end) lo = tc; else hi = tc;
    }
    [Xc, Uc] = fall(tc);
    Xs = brake(last(Xc), G);
  }
  const tb = Math.max(0.1 * (Xs.length - 1), 2), Xb = [], Ub = [];
  for (let i = 0; i <= Nb; i++) Xb.push(resample(Xs, i * (Xs.length - 1) / Nb));
  for (const x of Xb) {
    const n = Math.hypot(x[3], x[4], x[5]);
    Ub.push([-g * x[3] / n, -g * x[4] / n, -g * x[5] / n, g]);
  }
  for (let i = 1; i <= 3; i++) Ub[Nb + 1 - i] = Ub[Nb - 3].slice();
  Ub[Nb] = [g, 0, 0, g];
  const total = tc + tb, e = Xb[Nb], off = [e[0] - h_end, e[1], e[2], e[3] + lim.v_touch, e[4], e[5], 0];
  const slide = (X, s) => {
    for (let j = 0; j < 7; j++) X[j] -= s * s * off[j];
    X[4] -= 2 * s / total * off[1] * (1 - s);
    X[5] -= 2 * s / total * off[2] * (1 - s);
  };
  Xb.forEach((x, i) => slide(x, (tc + tb * i / Nb) / total));
  if (Xc) Xc.forEach((x, i) => slide(x, tc * i / Nc / total));
  return [tc, tb, Xc, Uc, Xb, Ub];
}

const sq = (a) => a[0] * a[0] + a[1] * a[1];

export function plan(veh, x0, wnd = [0, 0], opt = {}) {
  const { lim = LIMITS, b0 = null, burning: burning_ = false, guess = null, Nc = 8, Nb = 20, max_iter = 25, tol = 0.5, reserve = 0, steady = false, calm = 1 } = opt;
  let { lean = null } = opt, burning = burning_;
  const w_alpha = W.ALPHA * calm;
  if (!guess && !lean) {
    const n = Math.max(Math.hypot(x0[1], x0[2]), 1), a = 0.07 * x0[1] / n, b = 0.07 * x0[2] / n;
    let best = null;
    for (lean of [[a - b, b + a], [a + b, b - a], [0, 0]]) {
      if (best && best.ok && lean[0] === 0 && lean[1] === 0) break;
      const p = plan(veh, x0, wnd, { ...opt, lean });
      if (!best || (p.ok && !best.ok) || (p.ok === best.ok && p.cost < best.cost)) best = p;
    }
    return best;
  }
  const Gmin = veh.vac_level(lim.throttle_min === null ? veh.throttle_min : lim.throttle_min), Gplan = veh.vac_level(lim.throttle_max);
  const Gmax = steady ? veh.vac_level(1) : Gplan;
  const m_end = guess ? guess.xb[guess.xb.length - 1][6] : Math.max(x0[6] - 0.1 * veh.m_dry, 1.03 * veh.m_dry), h_end = veh.cg(m_end);
  let tc, tb, Xc, Uc, Xb, Ub;
  if (guess) {
    ({ tc, tb, xc: Xc, uc: Uc, xb: Xb, ub: Ub } = guess);
    burning = !Xc;
  } else [tc, tb, Xc, Uc, Xb, Ub] = first_guess(veh, x0, wnd, lim, h_end, Gmax, Nc, Nb, burning, lean);
  if (burning) {
    Xc = Uc = null;
    Xb = Xb.slice(); Xb[0] = Float64Array.from(x0);
  } else {
    Xc = Xc.slice(); Xc[0] = Float64Array.from(x0);
  }
  const nc = burning ? 0 : Nc + 1, nb = Nb + 1, pen = 100, st = Math.sin(lim.tilt), tr = lim.turn;
  let trust = guess ? 2 : 1, sa = Math.sin(lim.alpha);
  if (b0) {
    const z = zero_alpha(x0, wnd);
    sa = Math.max(sa, Math.hypot(b0[0] - z[0], b0[1] - z[1]) + 0.01);
  }

  const o1 = 7 * nc, o2 = o1 + 2 * nc, o3 = o2 + 7 * nb, TC = o3 + 4 * nb, TB = TC + 1, o4 = TB + 1, ni = (burning ? 0 : Nc) + Nb;
  const XC = (k, i) => 7 * k + i, UC = (k, i) => o1 + 2 * k + i, XB = (k, i) => o2 + 7 * k + i, UB = (k, i) => o3 + 4 * k + i;
  const NU = (k, i) => o4 + 7 * k + i, AB = (k, i) => o4 + 7 * ni + 7 * k + i, MISS = o4 + 14 * ni;
  const AL = (k, i) => MISS + 1 + 2 * k + i, SL = (k) => MISS + 1 + 2 * nc + k, n = MISS + 1 + 2 * nc + nc + nb;

  const defects = (tc, tb, Xc, Uc, Xb, Ub) => {
    const e = [];
    const leg = (X, U, dt, burn) => {
      for (let k = 0; k < X.length - 1; k++) {
        const f = shoot(veh, X[k], U[k], U[k + 1], dt, burn, wnd, lim.aero);
        for (let i = 0; i < 7; i++) e.push((f[i] - X[k + 1][i]) / SX[i]);
      }
    };
    if (Xc) leg(Xc, Uc, tc / Nc, false);
    leg(Xb, Ub, tb / Nb, true);
    return e;
  };
  const smooth = (Xc, Uc, Xb, Ub) => {
    let j = 0;
    for (const u of Ub) j += W.TILT * (u[1] * u[1] + u[2] * u[2]) / Gmax ** 2;
    if (steady) {
      for (const u of Ub) j += W.LEVEL * (u[3] - Gplan) ** 2 / Gplan ** 2;
      j += W.MISS * Math.hypot(Xb[Nb][1], Xb[Nb][2]) / 1000;
    }
    if (Xc) Xc.forEach((x, k) => { const z = zero_alpha(x, wnd); j += w_alpha * ((Uc[k][0] - z[0]) ** 2 + (Uc[k][1] - z[1]) ** 2); });
    return j;
  };
  const over = (Xc, Uc, Xb, Ub) => {
    const a = [0];
    if (Xc) Xc.forEach((x, k) => { const z = zero_alpha(x, wnd); a.push(Math.hypot(Uc[k][0] - z[0], Uc[k][1] - z[1]) - alpha_limit(x, wnd, sa, FALL_MAX * sa)); });
    if (lim.aero) Xb.forEach((x, k) => {
      const sk = alpha_limit(x, wnd, sa), u = Ub[k];
      if (sk < 0.5) { const z = zero_alpha(x, wnd); a.push(Math.hypot(u[1] / u[3] - z[0], u[2] / u[3] - z[1]) - sk); }
    });
    return a.map((v) => Math.max(v, 0));
  };
  const sum = (a) => a.reduce((s, v) => s + v, 0), sabs = (a) => a.reduce((s, v) => s + Math.abs(v), 0), mabs = (a) => a.reduce((s, v) => Math.max(s, Math.abs(v)), 0);
  const cost = (Xc, Uc, Xb, Ub, d) => -Xb[Nb][6] / 1000 + smooth(Xc, Uc, Xb, Ub) + W.OVER * sum(over(Xc, Uc, Xb, Ub)) + pen * sabs(d);

  let dfc = defects(tc, tb, Xc, Uc, Xb, Ub), J_old = cost(Xc, Uc, Xb, Ub, dfc);
  let why = "did not converge", it = 0, done = false, lin = null;
  const history = [];
  while (it < max_iter) {
    it++;
    lin ||= [burning ? null : linearise(veh, Xc, Uc, tc / Nc, false, wnd, lim.aero), linearise(veh, Xb, Ub, tb / Nb, true, wnd, lim.aero)];
    const c = new Conic(n);
    c.q[XB(Nb, 6)] = -1;
    for (let k = 0; k < ni; k++) for (let i = 0; i < 7; i++) {
      c.q[AB(k, i)] = pen;
      c.le([NU(k, i), 1, AB(k, i), -1], 0);
      c.le([NU(k, i), -1, AB(k, i), -1], 0);
    }
    c.p.fill(1e-7, 0, o4);
    c.p.fill(2 * w_alpha * SF ** 2, MISS + 1, SL(0));
    c.q.fill(W.OVER, SL(0));
    for (let k = 0; k < nc + nb; k++) c.le([SL(k), -1], 0);
    for (let k = 0; k < nb; k++) {
      if (steady) {
        c.p[UB(k, 3)] = 2 * W.LEVEL * (SB / Gplan) ** 2;
        c.q[UB(k, 3)] = -2 * W.LEVEL * SB / Gplan;
      }
      c.p[UB(k, 1)] = c.p[UB(k, 2)] = 2 * W.TILT * (SB / Gmax) ** 2;
    }
    const dynamics = ([ends, jac], X, U, XX, UU, tt, T, N, nu, off) => {
      const SU = nu === 4 ? SB : SF;
      for (let k = 0; k < N; k++) for (let i = 0; i < 7; i++) {
        const J = jac[k], row = [XX(k + 1, i), 1, NU(off + k, i), -1];
        let rhs = ends[k][i] / SX[i];
        for (let j = 0; j < 7; j++) { row.push(XX(k, j), -J[j][i]); rhs -= J[j][i] * X[k][j] / SX[j]; }
        for (let j = 0; j < nu; j++) {
          row.push(UU(k, j), -J[7 + j][i], UU(k + 1, j), -J[7 + nu + j][i]);
          rhs -= (J[7 + j][i] * U[k][j] + J[7 + nu + j][i] * U[k + 1][j]) / SU;
        }
        row.push(tt, -J[7 + 2 * nu][i]);
        rhs -= J[7 + 2 * nu][i] * T / ST;
        c.eq(row, rhs);
      }
    };
    const first = burning ? XB : XC;
    for (let i = 0; i < 7; i++) c.eq([first(0, i), 1], x0[i] / SX[i]);
    if (burning) c.eq([TC, 1], 0);
    else {
      dynamics(lin[0], Xc, Uc, XC, UC, TC, tc, Nc, 2, 0);
      for (let i = 0; i < 7; i++) c.eq([XB(0, i), 1, XC(Nc, i), -1], 0);
      for (let k = 0; k < nc; k++) {
        const [z, D] = slopes((x) => zero_alpha(x, wnd), Xc[k]);
        for (let i = 0; i < 2; i++) {
          const row = [AL(k, i), 1, UC(k, i), -1];
          let rhs = -z[i] / SF;
          HV.forEach((m, j) => { row.push(XC(k, m), D[j][i] / SF); rhs += D[j][i] / SF * Xc[k][m] / SX[m]; });
          c.eq(row, rhs);
        }
        const [sk, dk] = slopes((x) => alpha_limit(x, wnd, sa, FALL_MAX * sa), Xc[k]), row = [SL(k), 1 / SF];
        let konst = sk / SF;
        HV.forEach((m, j) => { row.push(XC(k, m), dk[j] / SF); konst -= dk[j] / SF * Xc[k][m] / SX[m]; });
        c.soc([[row, konst], [[AL(k, 0), 1], 0], [[AL(k, 1), 1], 0]]);
        if (k < Nc) c.soc([[[TC, tr * ST / Nc / SF], 1e-3 / SF], [[UC(k + 1, 0), 1, UC(k, 0), -1], 0], [[UC(k + 1, 1), 1, UC(k, 1), -1], 0]]);
      }
      if (b0) for (let i = 0; i < 2; i++) c.eq([UC(0, i), 1], b0[i] / SF);
      c.le([TC, -1], 0);
      for (let i = 0; i < 2; i++) {
        const b = Ub[0][1 + i] / Ub[0][3];
        c.eq([UB(0, 1 + i), 1, UC(Nc, i), -Ub[0][3] * SF / SB, UB(0, 3), -b], -b * Ub[0][3] / SB);
      }
    }
    dynamics(lin[1], Xb, Ub, XB, UB, TB, tb, Nb, 4, ni - Nb);
    c.le([TB, -1], -0.5 / ST);
    for (let k = 0; k < nb; k++) {
      c.soc([[[UB(k, 3), 1], 0], [[UB(k, 0), 1], 0], [[UB(k, 1), 1], 0], [[UB(k, 2), 1], 0]]);
      c.le([UB(k, 3), 1], Gmax / SB);
      c.le([UB(k, 3), -1], -Gmin / SB);
      c.soc([[[UB(k, 3), st], 0], [[UB(k, 1), 1], 0], [[UB(k, 2), 1], 0]]);
      if (k > 0) c.le([XB(k, 0), -1], -(h_end - 0.5) / SX[0]);
      const g = Ub[k][3], [sk, dk] = slopes((x) => alpha_limit(x, wnd, sa), Xb[k]);
      if (lim.aero && sk < 0.5) {
        const [z, D] = slopes((x) => zero_alpha(x, wnd), Xb[k]), top = [UB(k, 3), sk, SL(nc + k), g / SB];
        let konst = 0;
        HV.forEach((m, j) => { top.push(XB(k, m), dk[j] * g / SB); konst -= dk[j] * g / SB * Xb[k][m] / SX[m]; });
        const e = [[top, konst]];
        for (let i = 0; i < 2; i++) {
          const row = [UB(k, 1 + i), 1, UB(k, 3), -z[i]];
          let a = 0;
          HV.forEach((m, j) => { row.push(XB(k, m), -D[j][i] * g / SB); a += D[j][i] * g / SB * Xb[k][m] / SX[m]; });
          e.push([row, a]);
        }
        c.soc(e);
      }
      if (k < Nb) {
        const e = [[[TB, tr * ST / Nb], 1e-3]];
        for (const i of [1, 2]) {
          const row = [];
          let a = 0;
          for (const [m, sign] of [[k + 1, 1], [k, -1]]) {
            row.push(UB(m, i), sign * SB / Ub[m][3], UB(m, 3), -sign * SB * Ub[m][i] / Ub[m][3] ** 2);
            a += sign * Ub[m][i] / Ub[m][3];
          }
          e.push([row, a]);
        }
        c.soc(e);
      }
    }
    if (burning && b0) for (let i = 0; i < 2; i++) c.eq([UB(0, 1 + i), 1, UB(0, 3), -b0[i]], 0);
    [h_end, 0, 0, -lim.v_touch, 0, 0].forEach((v, i) => { if (!(steady && (i === 1 || i === 2))) c.eq([XB(Nb, i), 1], v / SX[i]); });
    if (steady) {
      c.soc([[[MISS, 1], 0], [[XB(Nb, 1), 1], 0], [[XB(Nb, 2), 1], 0]]);
      c.q[MISS] = W.MISS;
    } else c.eq([MISS, 1], 0);
    c.eq([UB(Nb, 1), 1], 0);
    c.eq([UB(Nb, 2), 1], 0);
    c.le([XB(Nb, 6), -1], -(veh.m_dry + reserve) / SX[6]);
    for (const [t, v] of burning ? [[TB, tb]] : [[TC, tc], [TB, tb]]) {
      c.le([t, 1], (v + 3 * trust) / ST);
      c.le([t, -1], -(v - 3 * trust) / ST);
    }
    for (const [X, XX] of burning ? [[Xb, XB]] : [[Xc, XC], [Xb, XB]])
      for (let k = 1; k < X.length; k++) c.soc([[[], trust], ...[0, 1, 2, 3, 4, 5].map((i) => [[XX(k, i), 1], -X[k][i] / SX[i]])]);
    for (let k = 0; k < nb; k++) c.soc([[[], 3 * trust], ...[0, 1, 2].map((i) => [[UB(k, i), 1], -Ub[k][i] / SB])]);

    const [sol, status] = c.solve();
    if (!sol) {
      why = status === "infeasible" ? "no landing meets the limits" : "solver stopped: " + status;
      break;
    }
    const grab = (at, rows, cols, scale) => Array.from({ length: rows }, (_, k) => Float64Array.from({ length: cols }, (_, i) => sol[at + cols * k + i] * (scale[i] ?? scale)));
    const nXb = grab(o2, nb, 7, SX), nUb = grab(o3, nb, 4, SB), nXc = burning ? null : grab(0, nc, 7, SX), nUc = burning ? null : grab(o1, nc, 2, SF);
    const ntc = burning ? 0 : Math.max(sol[TC] * ST, 0), ntb = sol[TB] * ST, nd = defects(ntc, ntb, nXc, nUc, nXb, nUb), J_new = cost(nXc, nUc, nXb, nUb, nd);
    let J_lin = -sol[XB(Nb, 6)] + smooth(null, null, nXb, nUb), step = 0;
    for (let i = MISS + 1; i < SL(0); i++) J_lin += w_alpha * SF ** 2 * sol[i] ** 2;
    for (let i = SL(0); i < n; i++) J_lin += W.OVER * sol[i];
    for (let i = o4; i < o4 + 7 * ni; i++) J_lin += pen * Math.abs(sol[i]);
    for (let k = 0; k < nb; k++) for (let i = 0; i < 6; i++) step = Math.max(step, 1000 * Math.abs(nXb[k][i] - Xb[k][i]) / SX[i]);
    const ratio = (J_old - J_new) / Math.max(J_old - J_lin, 1e-9), accept = J_new < J_old + 1e-6 || step < tol || (it === 1 && !guess);
    history.push({ fuel: x0[6] - nXb[Nb][6], step, accept });
    if (accept) {
      const J_prev = J_old;
      tc = ntc; tb = ntb; Xc = nXc; Uc = nUc; Xb = nXb; Ub = nUb; dfc = nd; J_old = J_new; lin = null;
      if (ratio > 0.7) trust = Math.min(trust * 2, 4);
      else if (ratio < 0.25) trust *= 0.5;
      if (step < tol || (Math.abs(J_prev - J_new) < 2e-5 && mabs(nd) < 1e-4)) { done = true; break; }
    } else {
      trust *= 0.3;
      if (trust < 1e-4) break;
    }
  }
  const big = mabs(dfc), past = mabs(over(Xc, Uc, Xb, Ub));
  if (big > 1e-4 || past > 3e-3) {
    why = done || why.includes("limits") ? "no landing meets the limits" : why;
    done = false;
  } else done = true;
  return { ok: done, why: done ? "" : why, tc, tb, xc: Xc, uc: Uc, xb: Xb, ub: Ub, fuel: x0[6] - Xb[Nb][6], cost: J_old, iters: it, defect: big, history };
}

// Planned state, control and phase at t seconds after the plan's start.
export function at(p, t) {
  const burn = !(p.xc && t < p.tc), X = burn ? p.xb : p.xc, U = burn ? p.ub : p.uc, n = X.length;
  let s = burn ? (t - p.tc) / p.tb * (n - 1) : t / p.tc * (n - 1);
  s = Math.min(Math.max(s, 0), n - 1);
  const k = Math.min(Math.floor(s), n - 2), f = s - k, d = (burn ? p.tb : p.tc) / (n - 1), a = X[k], b = X[k + 1];
  const x = Array.from(a, (v, j) => v * (1 - f) + b[j] * f);
  for (let i = 0; i < 3; i++)
    x[i] = (1 + 2 * f) * (1 - f) ** 2 * a[i] + f * (1 - f) ** 2 * d * a[i + 3] + f * f * (3 - 2 * f) * b[i] - f * f * (1 - f) * d * b[i + 3];
  return [x, Array.from(U[k], (v, j) => v * (1 - f) + U[k + 1][j] * f), burn];
}
