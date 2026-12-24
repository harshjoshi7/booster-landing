"""Full 6-DOF booster: rigid body with changing mass, engine gimbal, grid fins, thruster torque.

World axes: x up, y and z horizontal. Body axes: x from the engines to the nose, y and z lateral;
upright means body = world. Attitude is a quaternion (body to world). Plain floats throughout, so
that web/js/sixdof.js is a line-by-line port.

State list s: 0-2 position of the centre of mass, 3-5 velocity, 6-9 quaternion (w, x, y, z),
10-12 body rates, 13 mass, 14 engine level (vacuum thrust, N), 15-16 gimbal (y, z force angle),
17-18 fin deflection (y, z).
"""
import math

from .atmosphere import G0, R_AIR

N_STATE = 19


def air1(h):
    h = max(h, 0.0)
    if h <= 11000.0:
        T = 288.15 - 0.0065 * h
        p = 101325.0 * (T / 288.15) ** (G0 / (R_AIR * 0.0065))
    elif h <= 20000.0:
        T = 216.65
        p = 22632.06 * math.exp(-G0 * (h - 11000.0) / (R_AIR * T))
    else:
        T = 216.65 + 0.001 * (h - 20000.0)
        p = 5474.889 * (T / 216.65) ** (-G0 / (R_AIR * 0.001))
    return p / (R_AIR * T), p, math.sqrt(1.4 * R_AIR * T)


def interp1(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    return ys[-1]


def rot(q, v):
    """body to world"""
    w, x, y, z = q
    a, b, c = v
    return ((1 - 2 * (y * y + z * z)) * a + 2 * (x * y - w * z) * b + 2 * (x * z + w * y) * c,
            2 * (x * y + w * z) * a + (1 - 2 * (x * x + z * z)) * b + 2 * (y * z - w * x) * c,
            2 * (x * z - w * y) * a + 2 * (y * z + w * x) * b + (1 - 2 * (x * x + y * y)) * c)


def rot_inv(q, v):
    return rot((q[0], -q[1], -q[2], -q[3]), v)


class Constants:
    """Vehicle numbers unpacked once, as plain floats."""

    def __init__(self, veh):
        from .vehicle import CDA_M, CDA_MACH, M_REF
        self.veh = veh
        self.S_lin, self.S_cf = float(veh.S_lin), float(veh.S_cf)
        self.x_cp, self.x_mid, self.x_fin = veh.x_cp, veh.x_mid, veh.x_fin
        self.fin = veh.fin_area * veh.fin_slope
        self.pAe, self.c = veh.pAe, veh.c
        self.mach = [float(x) for x in CDA_MACH]
        self.cda = [float(x) * M_REF * float(veh.ref_scale) for x in CDA_M]


def body_aero(k, s, wind_v, m_scale=1.0, d_scale=1.0):
    """Aerodynamic force on the body in body axes, without the fins' deflection, and its moment.
    Also returns dynamic pressure and air density."""
    q = s[6:10]
    rho, p, a = air1(s[0])
    w = rot_inv(q, (s[3], s[4] - wind_v[0], s[5] - wind_v[1]))
    V = math.sqrt(w[0] ** 2 + w[1] ** 2 + w[2] ** 2 + 1e-6)
    qd = 0.5 * rho * V * V
    D = qd * interp1(V / a, k.mach, k.cda) * d_scale / V
    F = [-D * w[0], -D * w[1], -D * w[2]]
    M = [0.0, 0.0, 0.0]
    cg = float(k.veh.cg(s[13]))
    wy, wz = s[11], s[12]
    for x, lin, cf in ((k.x_cp, k.S_lin, 0.0), (k.x_mid, 0.0, k.S_cf), (k.x_fin, k.fin, 0.0)):
        l = x - cg
        ey, ez = (w[1] + wz * l) / V, (w[2] - wy * l) / V
        n = qd * m_scale * (lin + cf * math.sqrt(ey * ey + ez * ez))
        fy, fz = -n * ey, -n * ez
        F[1] += fy
        F[2] += fz
        M[1] -= l * fz
        M[2] += l * fy
    return F, M, qd, p


def derivative(k, s, wind_v, rcs, m_scale=1.0, d_scale=1.0, t_scale=1.0):
    veh = k.veh
    q, m = s[6:10], s[13]
    F, M, qd, p = body_aero(k, s, wind_v, m_scale, d_scale)
    cg = float(veh.cg(m))
    # fins
    l = k.x_fin - cg
    fy, fz = -qd * k.fin * s[17], -qd * k.fin * s[18]
    # engine
    T = max(s[14] - p / 101325.0 * k.pAe, 0.0) * t_scale if s[14] > 0 else 0.0
    ty, tz = T * math.sin(s[15]), T * math.sin(s[16])
    tx = math.sqrt(max(T * T - ty * ty - tz * tz, 0.0))
    F = (F[0] + tx, F[1] + fy + ty, F[2] + fz + tz)
    M = (rcs[0], M[1] - l * fz + cg * tz + rcs[1], M[2] + l * fy - cg * ty + rcs[2])
    Ix, Iy = veh.inertia(m)
    wx, wy, wz = s[10], s[11], s[12]
    a = rot(q, F)
    qw, qx, qy, qz = q
    return [s[3], s[4], s[5], a[0] / m - G0, a[1] / m, a[2] / m,
            0.5 * (-qx * wx - qy * wy - qz * wz), 0.5 * (qw * wx + qy * wz - qz * wy),
            0.5 * (qw * wy + qz * wx - qx * wz), 0.5 * (qw * wz + qx * wy - qy * wx),
            M[0] / Ix, (M[1] - (Ix - Iy) * wz * wx) / Iy, (M[2] - (Iy - Ix) * wx * wy) / Iy,
            -s[14] / k.c, 0.0, 0.0, 0.0, 0.0, 0.0]


def rk4(k, s, dt, *args):
    k1 = derivative(k, s, *args)
    k2 = derivative(k, [a + dt / 2 * b for a, b in zip(s, k1)], *args)
    k3 = derivative(k, [a + dt / 2 * b for a, b in zip(s, k2)], *args)
    k4 = derivative(k, [a + dt * b for a, b in zip(s, k3)], *args)
    s = [a + dt / 6 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(s, k1, k2, k3, k4)]
    n = math.sqrt(sum(x * x for x in s[6:10]))
    s[6:10] = [x / n for x in s[6:10]]
    return s


def axis_quaternion(by, bz):
    """Smallest rotation that points the body axis along (sqrt(1 - by^2 - bz^2), by, bz)."""
    bx = math.sqrt(max(1 - by * by - bz * bz, 0.0))
    w = math.sqrt((1 + bx) / 2)
    return [w, 0.0, -bz / (2 * w), by / (2 * w)]
