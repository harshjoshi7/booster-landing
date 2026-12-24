"""US Standard Atmosphere 1976 to 32 km, and a simple wind profile."""
import numpy as np

G0 = 9.80665
R_AIR = 287.0529


def air(h):
    """density [kg/m^3], pressure [Pa], speed of sound [m/s] at altitude h [m]; works on arrays"""
    h = np.maximum(h, 0.0)
    T1 = 288.15 - 0.0065 * np.minimum(h, 11000.0)
    p1 = 101325.0 * (T1 / 288.15) ** (G0 / (R_AIR * 0.0065))
    p2 = p1 * np.exp(-G0 * (np.clip(h, 11000.0, 20000.0) - 11000.0) / (R_AIR * 216.65))
    T3 = 216.65 + 0.001 * np.maximum(h - 20000.0, 0.0)
    p = p2 * (T3 / 216.65) ** (-G0 / (R_AIR * 0.001))
    T = np.where(h > 20000.0, T3, T1)
    return p / (R_AIR * T), p, np.sqrt(1.4 * R_AIR * T)


def wind(h, w10, toward):
    """Wind velocity (y, z) [m/s]. Power law (exponent 1/7) from the 10 m value w10, constant above 1 km.
    `toward` is the direction the air moves to, in radians from +y."""
    s = w10 * (np.clip(h, 1.0, 1000.0) / 10.0) ** (1.0 / 7.0)
    return s * np.cos(toward), s * np.sin(toward)
