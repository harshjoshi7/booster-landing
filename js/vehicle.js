// Booster definition, atmosphere, mass properties and trimmed aerodynamics.
// Mirrors boosterlanding/vehicle.py and atmosphere.py; see those for units, sources and assumptions.
export const G0 = 9.80665, R_AIR = 287.0529, P0 = 101325;
export const CDA_MACH = [0.9, 1.1, 1.4, 1.7, 2.2];
export const CDA_M = [0.5087e-3, 0.4706e-3, 0.5706e-3, 0.5751e-3, 0.7020e-3];
export const M_REF = 27000;
const RAD = Math.PI / 180;

export function air(h) {                               // [density, pressure, speed of sound]
  h = Math.max(h, 0);
  let T, p;
  if (h <= 11000) {
    T = 288.15 - 0.0065 * h;
    p = 101325 * Math.pow(T / 288.15, G0 / (R_AIR * 0.0065));
  } else if (h <= 20000) {
    T = 216.65;
    p = 22632.06 * Math.exp(-G0 * (h - 11000) / (R_AIR * T));
  } else {
    T = 216.65 + 0.001 * (h - 20000);
    p = 5474.889 * Math.pow(T / 216.65, -G0 / (R_AIR * 0.001));
  }
  return [p / (R_AIR * T), p, Math.sqrt(1.4 * R_AIR * T)];
}

export function wind(h, w10, toward) {
  const s = w10 * Math.pow(Math.min(Math.max(h, 1), 1000) / 10, 1 / 7);
  return [s * Math.cos(toward), s * Math.sin(toward)];
}

export function interp1(x, xs, ys) {
  if (x <= xs[0]) return ys[0];
  for (let i = 1; i < xs.length; i++)
    if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys[ys.length - 1];
}

const DEFAULT = {
  name: "Falcon 9-size booster", m_dry: 22200, length: 41.2, diameter: 3.66, T_sl: 845e3, isp_sl: 282, isp_vac: 311,
  n_burn: 1, throttle_min: 0.57, base_fraction: 0.28, x_base: 1.5, x_prop: 8, x_cp: 4, fin_area: 5, fin_slope: 3,
  fin_max: 20 * RAD, fin_rate: 60 * RAD, gimbal_max: 5 * RAD, gimbal_rate: 20 * RAD, throttle_lag: 0.15,
  rcs_torque: 30e3, cda_scale: 1, legs_span: 18,
};

export class Vehicle {
  constructor(over = {}) {
    Object.assign(this, DEFAULT, over);
    this.S = Math.PI / 4 * this.diameter ** 2;
    this.T_vac = this.n_burn * this.T_sl * this.isp_vac / this.isp_sl;
    this.pAe = this.T_vac - this.n_burn * this.T_sl;
    this.c = this.isp_vac * G0;
    this.x_fin = this.length - 3;
    this.x_mid = this.length / 2;
    this.ref_scale = this.S / (Math.PI / 4 * 3.66 ** 2) * this.cda_scale;
    this.S_lin = 2 * this.S;
    this.S_cf = 1.2 * this.length * this.diameter;
    this.cda = CDA_M.map((v) => v * M_REF * this.ref_scale);
    const cg = this.cg(1.1 * this.m_dry), arm = this.x_fin - cg;
    this.k1 = 1 - (this.x_cp - cg) / arm;
    this.k2 = 1 - (this.x_mid - cg) / arm;
  }
  vac_level(throttle) { return throttle * (this.T_vac - this.pAe) + this.pAe; }
  cg(m) {
    const x_dry = this.base_fraction * this.x_base + (1 - this.base_fraction) * this.x_mid;
    return (this.m_dry * x_dry + (m - this.m_dry) * this.x_prop) / m;
  }
  inertia(m) {
    const cg = this.cg(m), mb = this.base_fraction * this.m_dry;
    const ms = this.m_dry - mb, mp = m - this.m_dry, r = this.diameter / 2;
    const iy = mb * (this.x_base - cg) ** 2 + ms * (this.length ** 2 / 12 + r * r / 2 + (this.x_mid - cg) ** 2) + mp * (this.x_prop - cg) ** 2;
    return [ms * r * r + 0.5 * (mb + mp) * r * r, iy];
  }
}

export function aero_trimmed(veh, h, w0, w1, w2, b0, b1, b2, out) {
  const [rho, , a] = air(h);
  const V = Math.sqrt(w0 * w0 + w1 * w1 + w2 * w2 + 1e-6), q = 0.5 * rho * V * V;
  const e0 = w0 / V, e1 = w1 / V, e2 = w2 / V, d = e0 * b0 + e1 * b1 + e2 * b2;
  const n0 = e0 - d * b0, n1 = e1 - d * b1, n2 = e2 - d * b2;
  const s = Math.sqrt(n0 * n0 + n1 * n1 + n2 * n2 + 1e-12);
  const D = q * interp1(V / a, CDA_MACH, veh.cda), N = q * (veh.k1 * veh.S_lin + veh.k2 * veh.S_cf * s);
  out[0] = -D * e0 - N * n0;
  out[1] = -D * e1 - N * n1;
  out[2] = -D * e2 - N * n2;
  return q;
}
