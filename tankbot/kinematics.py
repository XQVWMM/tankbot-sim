"""B1 + D2: kinematika diferensial/skid-steer dan pemetaan (v, w) <-> kecepatan roda <-> PWM."""
from dataclasses import dataclass
import numpy as np
from .params import B_WHEEL, V_MAX


def wheel_speeds(v, w, b=B_WHEEL, chi=1.0):
    """(v, w) -> (vL, vR). chi>1: lebar trek efektif lebih besar (skid-steer, b_eff = chi*b)."""
    be = chi * b
    return v - w * be / 2, v + w * be / 2


def vw_from_wheels(vl, vr, b=B_WHEEL, chi=1.0):
    return (vl + vr) / 2, (vr - vl) / (chi * b)


def step(pose, v, w, dt):
    """Integrasi pose eksak untuk (v, w) konstan selama dt. Sudut TIDAK di-wrap."""
    x, y, th = pose
    if abs(w) < 1e-9:
        return np.array([x + v * dt * np.cos(th), y + v * dt * np.sin(th), th])
    return np.array([x + v / w * (np.sin(th + w * dt) - np.sin(th)),
                     y - v / w * (np.cos(th + w * dt) - np.cos(th)),
                     th + w * dt])


def simulate(pose0, v_arr, w_arr, dt):
    P = np.zeros((len(v_arr) + 1, 3))
    P[0] = pose0
    for i, (v, w) in enumerate(zip(v_arr, w_arr)):
        P[i + 1] = step(P[i], v, w, dt)
    return P


def nonholonomic_residual(P, dt):
    """xdot*sin(th) - ydot*cos(th): harus ~0 (tidak ada kecepatan menyamping)."""
    xd = np.diff(P[:, 0]) / dt
    yd = np.diff(P[:, 1]) / dt
    th = P[:-1, 2] + 0  # sudut awal tiap langkah (cukup baik untuk dt kecil)
    thm = 0.5 * (P[:-1, 2] + P[1:, 2])
    return xd * np.sin(thm) - yd * np.cos(thm)


# ---------------- Kalibrasi dan PWM (Bagian D) ----------------
@dataclass
class TrackCal:
    """Parameter kalibrasi per trek. Kecepatan = k * (|PWM| - d0) * sign(PWM) bila |PWM| > d0, selain itu 0."""
    kL: float = 0.0036      # m/s per satuan PWM  [GANTI dgn hasil ukur]
    kR: float = 0.0036
    d0L: float = 60.0       # dead band (satuan PWM) [GANTI]
    d0R: float = 60.0
    b: float = B_WHEEL      # lebar trek efektif dari tes putar [GANTI]
    pwm_max: float = 255.0


def track_speed(pwm, k, d0):
    pwm = np.asarray(pwm, float)
    mag = np.clip(np.abs(pwm) - d0, 0, None)
    return np.sign(pwm) * k * mag


def pwm_from_speed(v, k, d0, pwm_max=255.0):
    """Invers: kecepatan trek -> PWM (dengan dead band)."""
    v = np.asarray(v, float)
    pwm = np.where(np.abs(v) < 1e-9, 0.0, np.sign(v) * (d0 + np.abs(v) / k))
    return np.clip(pwm, -pwm_max, pwm_max)


def vw_to_pwm(v, w, cal: TrackCal):
    """Fungsi (v, w) -> (PWM kiri, PWM kanan) memakai parameter hasil pengukuran."""
    vl, vr = wheel_speeds(v, w, cal.b)
    return (pwm_from_speed(vl, cal.kL, cal.d0L, cal.pwm_max),
            pwm_from_speed(vr, cal.kR, cal.d0R, cal.pwm_max))


def pwm_to_vw(pwmL, pwmR, cal: TrackCal):
    vl = track_speed(pwmL, cal.kL, cal.d0L)
    vr = track_speed(pwmR, cal.kR, cal.d0R)
    return vw_from_wheels(vl, vr, cal.b)
