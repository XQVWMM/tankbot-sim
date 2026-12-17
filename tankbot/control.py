"""B2: pengendali menuju titik dan menuju pose (gaya Corke), dengan batas kecepatan roda."""
import numpy as np
from .kinematics import step, wheel_speeds
from .params import B_WHEEL, V_MAX, V_CTRL
from .transforms import wrap


def limit_wheels(v, w, b=B_WHEEL, vmax=V_MAX):
    """Skala (v, w) bersama agar |vL|,|vR| <= vmax (arah busur dipertahankan)."""
    vl, vr = wheel_speeds(v, w, b)
    m = max(abs(vl), abs(vr))
    if m > vmax:
        s = vmax / m
        return v * s, w * s
    return v, w


def goto_point(pose0, goal, dt=0.02, vc=V_CTRL, Kv=1.5, Kh=4.0, tol=0.01, tmax=60.0, b=B_WHEEL):
    """v = min(vc, Kv*d)*max(cos(alpha),0), w = Kh*alpha. Berhenti saat jarak < tol."""
    pose = np.array(pose0, float)
    H = [pose.copy()]
    goal = np.asarray(goal, float)
    for _ in range(int(tmax / dt)):
        d = goal - pose[:2]
        rho = np.hypot(*d)
        if rho < tol:
            break
        alpha = wrap(np.arctan2(d[1], d[0]) - pose[2])
        v = min(vc, Kv * rho) * max(np.cos(alpha), 0.0)
        w = Kh * alpha
        v, w = limit_wheels(v, w, b)
        pose = step(pose, v, w, dt)
        H.append(pose.copy())
    H = np.array(H)
    return H, np.hypot(*(goal - H[-1, :2]))


def turn_in_place(pose, th_goal, dt=0.02, Kh=4.0, tol=np.deg2rad(0.5), tmax=10.0, b=B_WHEEL):
    pose = np.array(pose, float)
    H = [pose.copy()]
    for _ in range(int(tmax / dt)):
        e = wrap(th_goal - pose[2])
        if abs(e) < tol:
            break
        w = np.clip(Kh * e, -1.5, 1.5)
        pose = step(pose, 0.0, w, dt)
        H.append(pose.copy())
    return np.array(H)


def goto_pose(pose0, goal_pose, dt=0.02, krho=1.0, kalpha=3.0, kbeta=-1.0, vc=V_CTRL, tol=0.02,
              tmax=60.0, b=B_WHEEL):
    """Pengendali kutub (rho, alpha, beta). Syarat stabil: krho>0, kbeta<0, kalpha-krho>0.
    Hanya maju (cocok bila tujuan berada di depan robot, |alpha|<pi/2).
    Setelah rho < tol, robot berputar di tempat ke arah akhir."""
    pose = np.array(pose0, float)
    g = np.asarray(goal_pose, float)
    H = [pose.copy()]
    for _ in range(int(tmax / dt)):
        d = g[:2] - pose[:2]
        rho = np.hypot(*d)
        if rho < tol:
            break
        alpha = wrap(np.arctan2(d[1], d[0]) - pose[2])
        beta = wrap(g[2] - np.arctan2(d[1], d[0]))
        v = min(vc, krho * rho) * max(np.cos(alpha), 0.0)
        w = kalpha * alpha + kbeta * beta
        v, w = limit_wheels(v, w, b)
        pose = step(pose, v, w, dt)
        H.append(pose.copy())
    H = np.array(H)
    H2 = turn_in_place(H[-1], g[2], dt=dt, b=b)
    H = np.vstack([H, H2[1:]])
    pos_err = np.hypot(*(g[:2] - H[-1, :2]))
    head_err = abs(wrap(g[2] - H[-1, 2]))
    return H, pos_err, head_err


def follow_waypoints(pose0, wps, dt=0.02, vc=V_CTRL, Kh=4.0, accept=0.05, tol_last=0.01, Kv=1.5,
                     tmax=120.0, b=B_WHEEL):
    """Kejar titik jalan berurutan. Titik antara dianggap tercapai pada radius `accept`;
    titik terakhir didekati sampai tol_last."""
    pose = np.array(pose0, float)
    H = [pose.copy()]
    t = 0.0
    wps = np.asarray(wps, float)
    for i, wp in enumerate(wps):
        last = i == len(wps) - 1
        tol = tol_last if last else accept
        while t < tmax:
            d = wp - pose[:2]
            rho = np.hypot(*d)
            if rho < tol:
                break
            alpha = wrap(np.arctan2(d[1], d[0]) - pose[2])
            vmag = min(vc, Kv * rho) if last else vc
            v = vmag * max(np.cos(alpha), 0.0)
            w = Kh * alpha
            v, w = limit_wheels(v, w, b)
            pose = step(pose, v, w, dt)
            H.append(pose.copy())
            t += dt
    H = np.array(H)
    return H, np.hypot(*(wps[-1] - H[-1, :2]))
