// Full 6-DOF booster. Line-by-line port of boosterlanding/sixdof.py; the state list is described there.
import { G0, CDA_MACH, air, interp1 } from "./vehicle.js";

export function rot(q, v) {
  const [w, x, y, z] = q, [a, b, c] = v;
  return [(1 - 2 * (y * y + z * z)) * a + 2 * (x * y - w * z) * b + 2 * (x * z + w * y) * c,
    2 * (x * y + w * z) * a + (1 - 2 * (x * x + z * z)) * b + 2 * (y * z - w * x) * c,
    2 * (x * z - w * y) * a + 2 * (y * z + w * x) * b + (1 - 2 * (x * x + y * y)) * c];
}
export const rot_inv = (q, v) => rot([q[0], -q[1], -q[2], -q[3]], v);

export function body_aero(veh, s, wind_v, m_scale = 1, d_scale = 1) {
  const q = [s[6], s[7], s[8], s[9]], [rho, p, a] = air(s[0]);
  const w = rot_inv(q, [s[3], s[4] - wind_v[0], s[5] - wind_v[1]]);
  const V = Math.sqrt(w[0] ** 2 + w[1] ** 2 + w[2] ** 2 + 1e-6), qd = 0.5 * rho * V * V;
  const D = qd * interp1(V / a, CDA_MACH, veh.cda) * d_scale / V;
  const F = [-D * w[0], -D * w[1], -D * w[2]], M = [0, 0, 0], cg = veh.cg(s[13]), wy = s[11], wz = s[12];
  const add = (x, lin, cf) => {
    const l = x - cg, ey = (w[1] + wz * l) / V, ez = (w[2] - wy * l) / V;
    const n = qd * m_scale * (lin + cf * Math.sqrt(ey * ey + ez * ez)), fy = -n * ey, fz = -n * ez;
    F[1] += fy; F[2] += fz;
    M[1] -= l * fz; M[2] += l * fy;
  };
  add(veh.x_cp, veh.S_lin, 0);
  add(veh.x_mid, 0, veh.S_cf);
  add(veh.x_fin, veh.fin_area * veh.fin_slope, 0);
  return [F, M, qd, p];
}

export function derivative(veh, s, wind_v, rcs, m_scale = 1, d_scale = 1, t_scale = 1) {
  const q = [s[6], s[7], s[8], s[9]], m = s[13], fin = veh.fin_area * veh.fin_slope;
  const [F, M, qd, p] = body_aero(veh, s, wind_v, m_scale, d_scale);
  const cg = veh.cg(m), l = veh.x_fin - cg, fy = -qd * fin * s[17], fz = -qd * fin * s[18];
  const T = s[14] > 0 ? Math.max(s[14] - p / 101325 * veh.pAe, 0) * t_scale : 0;
  const ty = T * Math.sin(s[15]), tz = T * Math.sin(s[16]), tx = Math.sqrt(Math.max(T * T - ty * ty - tz * tz, 0));
  const a = rot(q, [F[0] + tx, F[1] + fy + ty, F[2] + fz + tz]);
  const m0 = rcs[0], m1 = M[1] - l * fz + cg * tz + rcs[1], m2 = M[2] + l * fy - cg * ty + rcs[2];
  const [Ix, Iy] = veh.inertia(m), wx = s[10], wy = s[11], wz = s[12], [qw, qx, qy, qz] = q;
  return [s[3], s[4], s[5], a[0] / m - G0, a[1] / m, a[2] / m,
    0.5 * (-qx * wx - qy * wy - qz * wz), 0.5 * (qw * wx + qy * wz - qz * wy),
    0.5 * (qw * wy + qz * wx - qx * wz), 0.5 * (qw * wz + qx * wy - qy * wx),
    m0 / Ix, (m1 - (Ix - Iy) * wz * wx) / Iy, (m2 - (Iy - Ix) * wx * wy) / Iy, -s[14] / veh.c, 0, 0, 0, 0, 0];
}

export function rk4(veh, s, dt, ...args) {
  const go = (k, h) => s.map((a, i) => a + h * k[i]);
  const k1 = derivative(veh, s, ...args), k2 = derivative(veh, go(k1, dt / 2), ...args);
  const k3 = derivative(veh, go(k2, dt / 2), ...args), k4 = derivative(veh, go(k3, dt), ...args);
  const r = s.map((a, i) => a + dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  const n = Math.hypot(r[6], r[7], r[8], r[9]);
  for (let i = 6; i < 10; i++) r[i] /= n;
  return r;
}

export function axis_quaternion(by, bz) {
  const w = Math.sqrt((1 + Math.sqrt(Math.max(1 - by * by - bz * bz, 0))) / 2);
  return [w, 0, -bz / (2 * w), by / (2 * w)];
}
