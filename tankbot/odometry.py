"""B4: rute persegi/lingkaran, odometri roda berderau, statistik Monte Carlo."""
import numpy as np
from .params import B_WHEEL, V_CTRL, SIGMA_D, SIGMA_BIAS


def route_commands(kind, dt=0.02, v=V_CTRL, side=2.0, radius=1.0, w_turn=1.0):
    """Perintah (v, w) per langkah dt + pose awal. Durasi dibulatkan ke kelipatan dt, lalu v/w
    disesuaikan supaya jarak/sudut tiap segmen tepat (rute persegi benar-benar menutup)."""
    V, W = [], []

    def seg(vv, ww, T):
        n = max(1, int(round(T / dt)))
        return np.full(n, vv * T / (n * dt)), np.full(n, ww * T / (n * dt))

    if kind == "square":
        pose0 = np.array([-side / 2, -side / 2, 0.0])
        for _ in range(4):
            a, b = seg(v, 0.0, side / v); V.append(a); W.append(b)
            a, b = seg(0.0, w_turn, (np.pi / 2) / w_turn); V.append(a); W.append(b)
    elif kind == "circle":
        pose0 = np.array([0.0, -radius, 0.0])
        a, b = seg(v, v / radius, 2 * np.pi * radius / v); V.append(a); W.append(b)
    else:
        raise ValueError(kind)
    return np.concatenate(V), np.concatenate(W), pose0


def wheel_increments(v, w, dt, b=B_WHEEL):
    """Jarak tempuh sebenarnya tiap roda per langkah."""
    return (v - w * b / 2) * dt, (v + w * b / 2) * dt


def noisy_increments(dL, dR, rng, n_runs=1, sigma_d=SIGMA_D, sigma_bias=SIGMA_BIAS, tick=None):
    """Derau pada jarak tempuh roda:
       - derau acak per langkah: N(0, sigma_d^2 * |d|)  (varians ~ jarak, tidak bergantung dt)
       - galat skala tetap per roda per lari: (1 + N(0, sigma_bias^2))  (toleransi diameter roda)
       - opsional kuantisasi enkoder: `tick` (m per pulsa) pada jarak kumulatif.
    Return (nL, nR) dengan bentuk (n_runs, steps)."""
    out = []
    for d in (dL, dR):
        d = np.broadcast_to(d, (n_runs, len(d)))
        scale = 1 + rng.normal(0, sigma_bias, (n_runs, 1))
        noise = rng.normal(0, 1, d.shape) * sigma_d * np.sqrt(np.abs(d))
        m = d * scale + noise
        if tick:
            cum = np.cumsum(m, axis=1)
            q = np.floor(cum / tick) * tick
            m = np.diff(q, axis=1, prepend=0.0)
        out.append(m)
    return out[0], out[1]


def integrate_odometry(nL, nR, pose0, b=B_WHEEL):
    """Dead reckoning dari penambahan jarak roda (nL, nR): bentuk (n_runs, steps) -> pose (steps+1, n_runs, 3)."""
    n, S = nL.shape
    P = np.zeros((S + 1, n, 3))
    P[0] = pose0
    dd = (nL + nR) / 2
    dth = (nR - nL) / b
    for k in range(S):
        phi = P[k, :, 2] + dth[:, k] / 2
        P[k + 1, :, 0] = P[k, :, 0] + dd[:, k] * np.cos(phi)
        P[k + 1, :, 1] = P[k, :, 1] + dd[:, k] * np.sin(phi)
        P[k + 1, :, 2] = P[k, :, 2] + dth[:, k]
    return P


def monte_carlo(kind, n_runs, rng, dt=0.02, **noise_kw):
    v, w, pose0 = route_commands(kind, dt=dt)
    dL, dR = wheel_increments(v, w, dt)
    truth = integrate_odometry(dL[None, :], dR[None, :], pose0)[:, 0, :]
    nL, nR = noisy_increments(dL, dR, rng, n_runs, **noise_kw)
    P = integrate_odometry(nL, nR, pose0)
    pos_err = np.hypot(P[:, :, 0] - truth[:, None, 0], P[:, :, 1] - truth[:, None, 1])
    head_err = np.rad2deg(np.abs((P[:, :, 2] - truth[:, None, 2] + np.pi) % (2 * np.pi) - np.pi))
    return dict(kind=kind, truth=truth, P=P, pos_err=pos_err, head_err=head_err, dt=dt,
                final_xy=P[-1, :, :2], pose0=pose0)


def summarize(mc):
    e = mc["pos_err"][-1]
    h = mc["head_err"][-1]
    return dict(rute=mc["kind"], n=len(e), pos_mean_cm=100 * e.mean(), pos_std_cm=100 * e.std(ddof=1),
                pos_max_cm=100 * e.max(), head_mean_deg=h.mean(), head_std_deg=h.std(ddof=1))
