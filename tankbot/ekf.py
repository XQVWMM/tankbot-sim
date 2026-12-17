"""B5: lokalisasi EKF (odometri roda + pengukuran jarak-arah ke landmark yang diketahui)
dan pemeriksaan konsistensi (NEES, cakupan 2-sigma).

State x = [x, y, theta]. Sensor berada di lidar, offset lx di depan pusat robot (A2).
"""
import numpy as np
from scipy.stats import chi2
from .params import (B_WHEEL, LANDMARKS, LIDAR_OFFSET, LIDAR_RANGE, SIGMA_D, SIGMA_RANGE,
                     SIGMA_BEARING, MEAS_PERIOD)
from .transforms import wrap
from . import odometry as odo


def predict(x, P, dd, dth, var_d, var_th):
    phi = x[2] + dth / 2
    xn = np.array([x[0] + dd * np.cos(phi), x[1] + dd * np.sin(phi), x[2] + dth])
    F = np.array([[1, 0, -dd * np.sin(phi)], [0, 1, dd * np.cos(phi)], [0, 0, 1]])
    G = np.array([[np.cos(phi), -0.5 * dd * np.sin(phi)], [np.sin(phi), 0.5 * dd * np.cos(phi)], [0, 1]])
    Q = np.diag([var_d, var_th])
    return xn, F @ P @ F.T + G @ Q @ G.T


def h_landmark(x, lm, lx):
    xs = x[0] + lx * np.cos(x[2]); ys = x[1] + lx * np.sin(x[2])
    dx, dy = lm[0] - xs, lm[1] - ys
    return np.array([np.hypot(dx, dy), wrap(np.arctan2(dy, dx) - x[2])])


def H_landmark(x, lm, lx):
    xs = x[0] + lx * np.cos(x[2]); ys = x[1] + lx * np.sin(x[2])
    dx, dy = lm[0] - xs, lm[1] - ys
    r2 = dx * dx + dy * dy
    r = np.sqrt(r2)
    dxdth, dydth = lx * np.sin(x[2]), -lx * np.cos(x[2])
    return np.array([[-dx / r, -dy / r, (dx * dxdth + dy * dydth) / r],
                     [dy / r2, -dx / r2, (dx * dydth - dy * dxdth) / r2 - 1]])


def update(x, P, z, lm, lx, Wm):
    H = H_landmark(x, lm, lx)
    nu = z - h_landmark(x, lm, lx)
    nu[1] = wrap(nu[1])
    S = H @ P @ H.T + Wm
    K = P @ H.T @ np.linalg.inv(S)
    x = x + K @ nu
    x[2] = wrap(x[2])
    I_KH = np.eye(3) - K @ H
    P = I_KH @ P @ I_KH.T + K @ Wm @ K.T  # bentuk Joseph (simetris, stabil)
    return x, P


def run_ekf(kind, n_trials, rng, dt=0.02, q_infl=1.0, landmarks=LANDMARKS, lx=LIDAR_OFFSET[0],
            sigma_r=SIGMA_RANGE, sigma_b=SIGMA_BEARING, meas_period=MEAS_PERIOD, use_landmarks=True,
            p0=(0.01, 0.01, np.deg2rad(1.0)), b=B_WHEEL, **noise_kw):
    """Jalankan n_trials lari. Kebenaran dasar = integrasi perintah ideal. Return dict hasil."""
    v, w, pose0 = odo.route_commands(kind, dt=dt)
    dL, dR = odo.wheel_increments(v, w, dt, b)
    truth = odo.integrate_odometry(dL[None, :], dR[None, :], pose0, b)[:, 0, :]
    S = len(v)
    meas_every = max(1, int(round(meas_period / dt)))
    Wm = np.diag([sigma_r ** 2, sigma_b ** 2])
    sd = noise_kw.get("sigma_d", SIGMA_D)

    est = np.zeros((n_trials, S + 1, 3)); dr = np.zeros_like(est)
    err_ekf = np.zeros((n_trials, S + 1, 3)); err_dr = np.zeros_like(err_ekf)
    nees = np.zeros((n_trials, S + 1)); sig = np.zeros((n_trials, S + 1, 3))
    nL, nR = odo.noisy_increments(dL, dR, rng, n_trials, **noise_kw)

    for i in range(n_trials):
        x = pose0.astype(float).copy(); P = np.diag(np.square(p0))
        xd = pose0.astype(float).copy()
        est[i, 0] = x; dr[i, 0] = xd
        for k in range(S):
            dd = (nL[i, k] + nR[i, k]) / 2
            dth = (nR[i, k] - nL[i, k]) / b
            s_abs = abs(nL[i, k]) + abs(nR[i, k])
            var_d = q_infl * sd ** 2 * s_abs / 4
            var_th = q_infl * sd ** 2 * s_abs / b ** 2
            phi = xd[2] + dth / 2
            xd = xd + np.array([dd * np.cos(phi), dd * np.sin(phi), dth])
            x, P = predict(x, P, dd, dth, var_d + 1e-12, var_th + 1e-12)
            if use_landmarks and (k + 1) % meas_every == 0:
                tp = truth[k + 1]
                xs = tp[0] + lx * np.cos(tp[2]); ys = tp[1] + lx * np.sin(tp[2])
                for lm in landmarks:
                    r = np.hypot(lm[0] - xs, lm[1] - ys)
                    if LIDAR_RANGE[0] <= r <= LIDAR_RANGE[1]:
                        z = h_landmark(tp, lm, lx) + rng.normal(0, [sigma_r, sigma_b])
                        z[1] = wrap(z[1])
                        x, P = update(x, P, z, lm, lx, Wm)
            est[i, k + 1] = x; dr[i, k + 1] = xd
            e = x - truth[k + 1]; e[2] = wrap(e[2])
            err_ekf[i, k + 1] = e
            ed = xd - truth[k + 1]; ed[2] = wrap(ed[2])
            err_dr[i, k + 1] = ed
            nees[i, k + 1] = e @ np.linalg.solve(P, e)
            sig[i, k + 1] = np.sqrt(np.diag(P))
    return dict(kind=kind, truth=truth, est=est, dr=dr, err_ekf=err_ekf, err_dr=err_dr, nees=nees,
                sig=sig, dt=dt, n=n_trials, landmarks=landmarks)


def consistency(res, alpha=0.05):
    """NEES rata-rata antar lari vs batas chi-kuadrat dua sisi (3 derajat kebebasan x N lari),
    dan cakupan 2-sigma untuk x, y, theta."""
    N = res["n"]
    nees_mean = res["nees"][:, 1:].mean(axis=0)
    lo = chi2.ppf(alpha / 2, 3 * N) / N
    hi = chi2.ppf(1 - alpha / 2, 3 * N) / N
    cover = (np.abs(res["err_ekf"][:, 1:, :]) <= 2 * res["sig"][:, 1:, :]).mean(axis=(0, 1))
    return dict(nees_mean=nees_mean, lo=lo, hi=hi, frac_inside=float(((nees_mean >= lo) & (nees_mean <= hi)).mean()),
                nees_avg=float(nees_mean.mean()), cover_2sigma=dict(zip("x y theta".split(), cover)))


def rmse_pos(err):
    return np.sqrt((err[:, :, 0] ** 2 + err[:, :, 1] ** 2).mean(axis=0))
