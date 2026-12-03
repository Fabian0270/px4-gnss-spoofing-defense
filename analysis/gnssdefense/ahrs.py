"""GNSS-independent attitude estimation from raw IMU (offline), for the IMU-bias sweep.

A minimal complementary filter (Mahony-style, proportional only): the gyro propagates the
attitude; the accelerometer pulls the tilt toward "specific force points opposite to gravity" with
time constant tau_level. tau_level = None gives pure gyro integration. No GNSS, magnetometer or
EKF2 state is used after initialisation, so GNSS spoofing cannot influence it.

Runs at a reduced rate (decimation of the 250 Hz IMU by averaging), in plain Python.
"""
from __future__ import annotations

import math

import numpy as np


def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def run_ahrs(t: np.ndarray, gyro: np.ndarray, f_body: np.ndarray, q0, tau_level: float | None,
             decimate: int = 5) -> tuple[np.ndarray, np.ndarray]:
    """Propagate attitude (body FRD -> NED quaternion [w, x, y, z]) from q0 at t[0].

    gyro: angular rate (rad/s), already including any injected bias; f_body: specific force (m/s^2).
    Returns (times, quaternions) at the decimated rate.
    """
    n = (len(t) // decimate) * decimate
    tt = t[:n].reshape(-1, decimate).mean(axis=1)
    g = gyro[:n].reshape(-1, decimate, 3).mean(axis=1)
    fb = f_body[:n].reshape(-1, decimate, 3).mean(axis=1)
    kp = 0.0 if tau_level is None else 1.0 / tau_level
    q = tuple(float(v) for v in q0)
    out = np.empty((len(tt), 4))
    out[0] = q
    for k in range(1, len(tt)):
        dt = tt[k] - tt[k - 1]
        wx, wy, wz = g[k]
        if kp > 0.0:
            # expected specific-force direction in body frame when not accelerating: R^T [0, 0, -1]
            qw, qx, qy, qz = q
            vx = -2.0 * (qx * qz - qw * qy)
            vy = -2.0 * (qy * qz + qw * qx)
            vz = -(1.0 - 2.0 * (qx * qx + qy * qy))
            fx, fy, fz = fb[k]
            nf = math.sqrt(fx * fx + fy * fy + fz * fz)
            if nf > 1e-6:
                fx, fy, fz = fx / nf, fy / nf, fz / nf
                # rotate the estimate toward the measured direction: correction = f_meas x v_expected
                wx += kp * (fy * vz - fz * vy)
                wy += kp * (fz * vx - fx * vz)
                wz += kp * (fx * vy - fy * vx)
        ang = math.sqrt(wx * wx + wy * wy + wz * wz) * dt
        if ang > 1e-12:
            s = math.sin(ang / 2) / (ang / dt)
            dq = (math.cos(ang / 2), wx * s, wy * s, wz * s)
        else:
            dq = (1.0, wx * dt / 2, wy * dt / 2, wz * dt / 2)
        q = _qmul(q, dq)
        nq = math.sqrt(q[0] ** 2 + q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
        q = (q[0] / nq, q[1] / nq, q[2] / nq, q[3] / nq)
        out[k] = q
    return tt, out


def tilt_deg(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    w, x, y, z = q.T
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    return roll, pitch
