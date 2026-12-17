"""A4: lintasan multi-segmen dengan profil kuintik (rest-to-rest) dan pembanding trapesium."""
import numpy as np


def quintic(tau):
    """s(tau), ds/dtau, d2s/dtau2 untuk tau in [0,1]; s(0)=0,s(1)=1, v=a=0 di ujung."""
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    ds = 30 * tau**2 - 60 * tau**3 + 30 * tau**4
    dds = 60 * tau - 180 * tau**2 + 120 * tau**3
    return s, ds, dds


def quintic_duration(L, vmax, amax):
    """Durasi minimum agar v_puncak (=15L/8T) <= vmax dan a_puncak (=10sqrt3 L/3T^2) <= amax."""
    return max(15 * L / (8 * vmax), np.sqrt(10 * np.sqrt(3) * L / (3 * amax)))


def plan_quintic(waypoints, vmax=0.4, amax=0.5, dt=0.01, dwell=0.0):
    """Lintasan lurus antar titik jalan, tiap segmen profil kuintik, berhenti di tiap titik jalan."""
    W = np.asarray(waypoints, float)
    out = {k: [] for k in ("t", "x", "y", "vx", "vy", "ax", "ay", "seg")}
    t0 = 0.0
    seg_info = []
    for i in range(len(W) - 1):
        d = W[i + 1] - W[i]
        L = np.linalg.norm(d)
        u = d / L
        T = quintic_duration(L, vmax, amax)
        n = int(np.ceil((T + dwell) / dt)) + 1
        t = np.arange(n) * dt
        tau = np.clip(t / T, 0, 1)
        s, ds, dds = quintic(tau)
        moving = t <= T
        v = np.where(moving, L * ds / T, 0.0)
        a = np.where(moving, L * dds / T**2, 0.0)
        p = W[i] + np.outer(L * s, u)
        out["t"].append(t0 + t)
        out["x"].append(p[:, 0]); out["y"].append(p[:, 1])
        out["vx"].append(v * u[0]); out["vy"].append(v * u[1])
        out["ax"].append(a * u[0]); out["ay"].append(a * u[1])
        out["seg"].append(np.full(n, i))
        seg_info.append((L, T))
        t0 += n * dt
    res = {k: np.concatenate(v) for k, v in out.items()}
    res["speed"] = np.hypot(res["vx"], res["vy"])
    # percepatan sepanjang lintasan bertanda (searah gerak = +)
    res["acc_along"] = res["ax"] * np.where(res["speed"] > 0, res["vx"] / np.maximum(res["speed"], 1e-12), 0) + \
        res["ay"] * np.where(res["speed"] > 0, res["vy"] / np.maximum(res["speed"], 1e-12), 0)
    res["segments"] = seg_info
    return res


def trapezoid_profile(L, vmax, amax, dt=0.01):
    """Pembanding: profil kecepatan trapesium (percepatan tidak kontinu -> hentakan/jerk tak hingga)."""
    ta = vmax / amax
    if L < vmax * ta:  # segitiga
        ta = np.sqrt(L / amax)
        vmax = amax * ta
    tc = (L - vmax * ta) / vmax
    T = 2 * ta + tc
    t = np.arange(0, T + dt, dt)
    a = np.where(t < ta, amax, np.where(t < ta + tc, 0.0, -amax))
    a[t > T] = 0
    v = np.clip(np.where(t < ta, amax * t, np.where(t < ta + tc, vmax, vmax - amax * (t - ta - tc))), 0, None)
    return t, v, a


def heading_from_path(res):
    """Arah gerak tiap segmen (rad), untuk menghubungkan ke pengendali."""
    h = np.arctan2(res["vy"], res["vx"])
    return h
