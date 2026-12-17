"""A2/A3: transformasi homogen 2D/3D, konversi orientasi, gimbal lock.
Konvensi RPY: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)  (ZYX, Tait-Bryan).
Kuaternion: [w, x, y, z], satuan, w >= 0.
"""
import numpy as np


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# ---------------- SE(2) ----------------
def se2(x, y, th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])


def se2_inv(T):
    Ti = np.eye(3)
    Ti[:2, :2] = T[:2, :2].T
    Ti[:2, 2] = -T[:2, :2].T @ T[:2, 2]
    return Ti


# ---------------- SE(3) ----------------
def rotx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def roty(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def se3(R=None, t=(0, 0, 0)):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def se3_inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def pose2d_to_se3(x, y, th, z=0.0):
    return se3(rotz(th), (x, y, z))


def transform_point(T, p):
    p = np.asarray(p, float)
    ph = np.append(p, 1.0)
    return (T @ ph)[: len(p)]


# ---------------- Orientasi ----------------
def rpy2r(roll, pitch, yaw):
    return rotz(yaw) @ roty(pitch) @ rotx(roll)


def r2rpy(R, tol=1e-9):
    """Return (roll, pitch, yaw, gimbal_lock_flag). Pada gimbal lock yaw diset 0."""
    sp = -R[2, 0]
    pitch = np.arcsin(np.clip(sp, -1, 1))
    if abs(np.cos(pitch)) > tol:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
        return roll, pitch, yaw, False
    yaw = 0.0
    roll = np.arctan2(R[0, 1], R[1, 1]) if sp > 0 else np.arctan2(-R[0, 1], R[1, 1])
    return roll, pitch, yaw, True


def axang2r(axis, angle):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K  # Rodrigues


def r2axang(R, tol=1e-9):
    ang = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if ang < tol:
        return np.array([1.0, 0, 0]), 0.0
    if abs(ang - np.pi) < 1e-6:  # sudut pi: sumbu dari (R+I)/2
        M = (R + np.eye(3)) / 2
        i = np.argmax(np.diag(M))
        k = M[:, i] / np.sqrt(M[i, i])
        return k / np.linalg.norm(k), ang
    k = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(ang))
    return k / np.linalg.norm(k), ang


def r2quat(R):
    t = np.trace(R)
    if t > 0:
        s = 2 * np.sqrt(t + 1)
        q = np.array([s / 4, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
        q = np.array([(R[2, 1] - R[1, 2]) / s, s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
    elif R[1, 1] > R[2, 2]:
        s = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
        q = np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s])
    else:
        s = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
        q = np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4])
    q = q / np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def quat2r(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def is_rotation(R, tol=1e-9):
    return np.allclose(R.T @ R, np.eye(3), atol=tol) and np.isclose(np.linalg.det(R), 1, atol=tol)


# ---------------- Gimbal lock ----------------
def rpy_rate_matrix(roll, pitch):
    """E(rpy): [roll_dot, pitch_dot, yaw_dot] -> omega (bingkai badan). det(E) = cos(pitch)."""
    sr, cr, sp, cp = np.sin(roll), np.cos(roll), np.sin(pitch), np.cos(pitch)
    return np.array([[1, 0, -sp], [0, cr, sr * cp], [0, -sr, cr * cp]])


def quat_integrate(q, omega_body, dt):
    """q_dot = 1/2 q (x) (0, omega). Tidak ada singularitas."""
    dq = 0.5 * quat_mul(q, np.array([0.0, *omega_body]))
    q = q + dq * dt
    return q / np.linalg.norm(q)
