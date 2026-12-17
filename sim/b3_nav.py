"""Node ROS 2 untuk uji B3 di Gazebo: A* di peta gudang, ikuti jalur, deteksi rintangan baru dengan lidar, replan.

Sama dengan notebook B3 (tankbot/planning.py): grid 40 x 40, sel 0,15 m, inflasi 1 sel, 8 tetangga, A*,
radius deteksi 4 sel (0,6 m). Bedanya: robot benar-benar bergerak di fisika Gazebo dan rintangan
dideteksi dari /scan lidar, bukan dari peta sebenarnya.
Pengendali = B2 menuju titik (K_v 1,5; K_h 4; v 0,3 m/s), titik jalan tiap 3 sel.
Pose diambil dari /truth (lokalisasi ideal); EKF B5 tidak ikut di kalang ini.

    python3 b3_nav.py --out hasil_b3        # dijalankan oleh run_b3.sh
    python3 b3_nav.py --selftest            # cek pemetaan scan -> sel tanpa ROS
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tankbot import planning as pl  # noqa: E402

RES, N, ARENA = 0.15, 40, 6.0
START, GOAL = (2, 2), (37, 37)
SENSE_R = 4 * RES            # 0,6 m, sama dengan sense_r = 4 sel di notebook
LIDAR_X = 0.08               # bingkai {L} di depan {R}
V_C, K_V, K_H, W_MAX = 0.30, 1.5, 4.0, 2.0
WP_STEP, WP_TOL, GOAL_TOL = 3, 0.08, 0.03
HITS_NEEDED = 3              # sel dianggap rintangan baru setelah kena >= 3 sinar (menolak derau 1 cm)


def to_cell(p):
    return (int(math.floor((p[0] + ARENA / 2) / RES)), int(math.floor((p[1] + ARENA / 2) / RES)))


def scan_cells(pose, ranges, a_min, a_inc):
    """Titik pantul lidar (dalam SENSE_R dari pusat robot) -> daftar sel grid."""
    x, y, th = pose
    lx, ly = x + LIDAR_X * math.cos(th), y + LIDAR_X * math.sin(th)
    out = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        a = th + a_min + i * a_inc
        px, py = lx + r * math.cos(a), ly + r * math.sin(a)
        if math.hypot(px - x, py - y) <= SENSE_R:
            c = to_cell((px, py))
            if 0 <= c[0] < N and 0 <= c[1] < N:
                out.append(c)
    return out


def waypoints(path):
    wp = [pl.grid_to_world(c) for c in path[WP_STEP::WP_STEP]]
    if not wp or tuple(wp[-1]) != tuple(pl.grid_to_world(path[-1])):
        wp.append(pl.grid_to_world(path[-1]))
    return wp


def control(pose, target, final):
    """Pengendali B2 menuju titik, dengan batas kecepatan roda 0,71 m/s."""
    d = target - pose[:2]
    rho = math.hypot(*d)
    alpha = math.atan2(math.sin(math.atan2(d[1], d[0]) - pose[2]), math.cos(math.atan2(d[1], d[0]) - pose[2]))
    v = min(V_C, K_V * rho if final else V_C) * max(math.cos(alpha), 0.0)
    w = max(-W_MAX, min(W_MAX, K_H * alpha))
    m = max(abs(v - w * 0.094), abs(v + w * 0.094))
    if m > 0.71:
        v, w = v * 0.71 / m, w * 0.71 / m
    return v, w, rho


def selftest():
    # robot di (0,0) menghadap +x, satu sinar lurus ke depan sejauh 0,30 m -> titik (0,38; 0) -> sel (22, 20)
    c = scan_cells((0.0, 0.0, 0.0), [0.30], 0.0, 0.0)
    assert c == [(22, 20)], c
    assert scan_cells((0.0, 0.0, 0.0), [2.0], 0.0, 0.0) == []  # di luar radius deteksi
    assert to_cell(pl.grid_to_world((7, 31))) == (7, 31)
    p, t = np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0])
    v, w, _ = control(p, t, False)
    assert abs(v - V_C) < 1e-9 and w == 0
    print("selftest OK")


def run(args):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node("b3_nav")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)
    st = {"pose": None, "t": None, "scan": None}

    def on_truth(m):
        q = m.pose.pose.orientation
        st["pose"] = np.array([m.pose.pose.position.x, m.pose.pose.position.y,
                               math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))])
        st["t"] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    node.create_subscription(Odometry, "/truth", on_truth, 10)
    node.create_subscription(LaserScan, "/scan", lambda m: st.__setitem__("scan", m), qos_profile_sensor_data)

    def send(v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        pub.publish(t)

    while rclpy.ok() and (st["pose"] is None or st["scan"] is None):
        rclpy.spin_once(node, timeout_sec=0.1)
    t_wait = st["t"] + args.tunda
    while rclpy.ok() and st["t"] < t_wait:
        send(0, 0)
        rclpy.spin_once(node, timeout_sec=0.05)

    grid = pl.make_warehouse(N)
    known = grid.copy()
    near_known = pl.inflate(grid, 1)
    hits = np.zeros_like(grid, dtype=int)
    plan = pl.search(pl.inflate(known, 1), START, GOAL, "astar")
    path, first, first_cost = plan["path"], plan["path"], plan["cost"]
    wp, k = waypoints(path), 0
    log, events = [], []
    t0 = st["t"]
    node.get_logger().info(f"A* awal: {len(path)} sel, {plan['cost'] * RES:.2f} m, diekspansi {plan['expanded']}")
    reached = False
    while rclpy.ok() and st["t"] - t0 < args.tmax:
        rclpy.spin_once(node, timeout_sec=0.02)
        pose, sc = st["pose"], st["scan"]
        cell = to_cell(pose)
        new = []
        fresh = sc is not st.get("last")  # tiap scan dihitung sekali
        st["last"] = sc
        for c in (scan_cells(pose, sc.ranges, sc.angle_min, sc.angle_increment) if fresh else []):
            if known[c[1], c[0]] or near_known[c[1], c[0]]:
                continue  # dinding/rak yang sudah ada di peta (plus 1 sel toleransi derau)
            hits[c[1], c[0]] += 1
            if hits[c[1], c[0]] == HITS_NEEDED:
                known[c[1], c[0]] = 1
                new.append(c)
        if new:
            infl = pl.inflate(known, 1)
            rest = path[path.index(cell):] if cell in path else path
            if any(infl[c[1], c[0]] for c in rest):
                send(0, 0)
                start = cell if not infl[cell[1], cell[0]] else min(
                    zip(*np.nonzero(infl == 0)), key=lambda q: (q[1] - cell[0]) ** 2 + (q[0] - cell[1]) ** 2)[::-1]
                plan = pl.search(infl, tuple(int(v) for v in start), GOAL, "astar")
                ev = dict(t=round(st["t"] - t0, 2), x=round(pose[0], 3), y=round(pose[1], 3), sel=str(cell),
                          sel_baru=len(new), diekspansi=plan["expanded"],
                          panjang_baru_m=round(plan["cost"] * RES, 2) if plan["path"] else None)
                events.append(ev)
                node.get_logger().info(f"replan #{len(events)}: {ev}")
                if plan["path"] is None:
                    break
                path, wp, k = plan["path"], waypoints(plan["path"]), 0
        final = k == len(wp) - 1
        v, w, rho = control(pose, wp[k], final)
        if not final and rho < WP_TOL:
            k += 1
            continue
        if final and rho < GOAL_TOL:
            reached = True
            break
        send(v, w)
        log.append((round(st["t"] - t0, 3), *(round(float(q), 4) for q in pose), round(v, 3), round(w, 3)))
    for _ in range(20):
        send(0, 0)
        rclpy.spin_once(node, timeout_sec=0.05)
    pose = st["pose"]
    err = math.hypot(*(pl.grid_to_world(GOAL) - pose[:2]))
    dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(log, log[1:]))
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "b3_lintasan.csv"), "w", newline="") as f:
        csv.writer(f).writerows([("t", "x", "y", "theta", "v", "w"), *log])
    with open(os.path.join(args.out, "b3_replan.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, ["t", "x", "y", "sel", "sel_baru", "diekspansi", "panjang_baru_m"])
        wr.writeheader()
        wr.writerows(events)
    with open(os.path.join(args.out, "b3_jalur.csv"), "w", newline="") as f:
        csv.writer(f).writerows([("rencana", "kx", "ky"), *[("awal", *c) for c in first], *[("akhir", *c) for c in path]])
    with open(os.path.join(args.out, "b3_ringkasan.csv"), "w", newline="") as f:
        csv.writer(f).writerows([("tercapai", "jumlah_replan", "jalur_awal_m", "jarak_tempuh_m", "durasi_s", "galat_akhir_cm"),
                                 (reached, len(events), round(first_cost * RES, 2),
                                  round(dist, 2), round(st["t"] - t0, 1), round(100 * err, 1))])
    node.get_logger().info(f"selesai: tercapai={reached}, replan={len(events)}, tempuh {dist:.2f} m, "
                           f"galat akhir {100 * err:.1f} cm, durasi {st['t'] - t0:.1f} s")
    rclpy.shutdown()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="hasil_b3")
    ap.add_argument("--tunda", type=float, default=3.0, help="detik waktu-sim sebelum mulai")
    ap.add_argument("--tmax", type=float, default=180.0)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    selftest() if a.selftest else run(a)
