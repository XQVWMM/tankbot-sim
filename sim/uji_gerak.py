"""Uji gerak robot 4WD di Gazebo: lurus 3 m, putar di tempat 360 derajat, lingkaran diameter 80 cm.

Perintah open-loop berbasis waktu (seperti robot asli). /truth = pose sebenarnya dari Gazebo,
/odom = hitungan ideal diff-drive dari putaran roda.

Ukuran hasil sama dengan pengukuran robot asli (segitiga siku-siku, cm):
  x = simpangan samping titik berhenti dari titik tujuan, y = selisih jarak tempuh (maju/mundur),
  z = sqrt(x^2 + y^2), sudut = atan2(|x|, |y|) dari arah maju.

    python3 uji_gerak.py --selftest                      # tanpa ROS
    python3 uji_gerak.py --test lurus --world uji_lurus  # butuh Gazebo + bridge (lihat run.sh)
"""
import argparse
import csv
import math
import os

TESTS = ("lurus", "putar", "lingkaran")


def plan(test, v, w, diameter=0.80, distance=3.0):
    """(v, omega, durasi, maju_target_m) untuk satu uji."""
    r = diameter / 2
    return {"lurus": (v, 0.0, distance / v, distance),
            "putar": (0.0, w, 2 * math.pi / w, 0.0),
            "lingkaran": (v, v / r, 2 * math.pi * r / v, 0.0)}[test]


def metrics(test, path, target_forward):
    """path = [(t, x, y, yaw)] di bingkai dunia; hasil relatif terhadap pose awal robot."""
    _, x0, y0, th0 = path[0]
    c, s = math.cos(th0), math.sin(th0)
    pts = [(c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0)) for _, x, y, _ in path]
    heading, prev = 0.0, th0
    for *_, th in path[1:]:
        heading += math.remainder(th - prev, 2 * math.pi)
        prev = th
    fwd, side = pts[-1]
    x_cm, y_cm = 100 * side, 100 * (fwd - target_forward)
    out = {"heading_deg": math.degrees(heading), "x_cm": x_cm, "y_cm": y_cm, "z_cm": math.hypot(x_cm, y_cm),
           "sudut_deg": math.degrees(math.atan2(abs(x_cm), abs(y_cm))), "diameter_cm": ""}
    if test == "lingkaran":
        xs, ys = zip(*pts)
        out["diameter_cm"] = 50 * ((max(xs) - min(xs)) + (max(ys) - min(ys)))
    return out


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def run(args):
    import subprocess
    import time

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = rclpy.create_node("uji_gerak")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)
    latest = {}

    def on_msg(key):
        def cb(m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = m.pose.pose
            latest[key] = (t, p.position.x, p.position.y, yaw_of(p.orientation))
        return cb

    node.create_subscription(Odometry, "/truth", on_msg("truth"), 50)
    node.create_subscription(Odometry, "/odom", on_msg("odom"), 50)

    def drive(v, w, duration, paths=None):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        start = latest["truth"][0]
        heard = time.monotonic()
        last = start
        while latest["truth"][0] - start < duration:
            pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)
            if latest["truth"][0] != last:
                last, heard = latest["truth"][0], time.monotonic()
                if paths is not None:
                    for k in paths:
                        paths[k].append(latest[k])
            elif time.monotonic() - heard > 10:
                raise SystemExit("/truth berhenti: Gazebo di-pause atau mati?")

    def reset():
        """Kembalikan robot ke titik awal (0,0) menghadap +x, supaya tiap percobaan mulai dari posisi yang sama."""
        r = subprocess.run(["ign", "service", "-s", f"/world/{args.world}/set_pose",
                            "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
                            "--timeout", "3000", "--req",
                            f'name: "{args.model}", position: {{x: 0, y: 0, z: 0}}, orientation: {{w: 1}}'],
                           capture_output=True, text=True)
        if "true" not in r.stdout:
            print("PERINGATAN: reset posisi gagal:", r.stdout, r.stderr)
        drive(0, 0, 1.5)

    try:
        deadline = time.monotonic() + 90
        while len(latest) < 2:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() > deadline:
                raise SystemExit("Tidak ada /truth atau /odom: cek Gazebo dan bridge.")
        drive(0, 0, args.tunda)  # beri waktu jendela Gazebo terbuka sebelum robot bergerak
        os.makedirs(args.out, exist_ok=True)
        rows = []
        v, w, duration, target = plan(args.test, args.v, args.w, args.diameter)
        for trial in range(1, args.trials + 1):
            reset()
            paths = {k: [latest[k]] for k in ("truth", "odom")}
            drive(v, w, duration, paths)
            drive(0, 0, 1.0, paths)
            with open(f"{args.out}/{args.test}_{trial}.csv", "w", newline="") as f:
                wr = csv.writer(f)
                wr.writerow(["source", "t_s", "x_m", "y_m", "yaw_rad"])
                for k, path in paths.items():
                    wr.writerows([k, *p] for p in path)
            for k, path in paths.items():
                rows.append({"test": args.test, "trial": trial, "source": k, "v": v, "omega": w,
                             "duration_s": duration, **metrics(args.test, path, target)})
            print({k: (round(val, 3) if isinstance(val, float) else val) for k, val in rows[-2].items()})
        with open(f"{args.out}/ringkasan_{args.test}.csv", "w", newline="") as f:
            wr = csv.DictWriter(f, rows[0].keys())
            wr.writeheader()
            wr.writerows(rows)
        print("Tersimpan di", args.out)
    finally:
        if rclpy.ok():
            pub.publish(Twist())
            rclpy.shutdown()


def selftest():
    for test in TESTS:
        v, w, duration, target = plan(test, 0.2, 1.0)
        x = y = 0.0
        th, n = math.pi / 2, 4000
        path = [(0.0, x, y, th)]
        dt = duration / n
        for i in range(n):
            mid = th + w * dt / 2
            x, y, th = x + v * math.cos(mid) * dt, y + v * math.sin(mid) * dt, th + w * dt
            path.append(((i + 1) * dt, x, y, math.remainder(th, 2 * math.pi)))
        m = metrics(test, path, target)
        assert m["z_cm"] < 0.01, (test, m)
        assert abs(m["heading_deg"] - (0 if test == "lurus" else 360)) < 1e-6, (test, m)
        if test == "lingkaran":
            assert abs(m["diameter_cm"] - 80) < 0.01, m
    # titik berhenti 3 cm ke kiri dan 4 cm kurang dari 3 m -> x=3, y=-4, z=5, sudut 36.87
    m = metrics("lurus", [(0, 0, 0, 0), (1, 2.96, 0.03, 0)], 3.0)
    assert abs(m["x_cm"] - 3) < 1e-9 and abs(m["y_cm"] + 4) < 1e-9 and abs(m["z_cm"] - 5) < 1e-9
    assert abs(m["sudut_deg"] - 36.8699) < 1e-3
    print("selftest OK")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--test", choices=TESTS)
    ap.add_argument("--v", type=float, default=0.2, help="m/s untuk lurus dan lingkaran")
    ap.add_argument("--w", type=float, default=1.0, help="rad/s untuk putar di tempat")
    ap.add_argument("--diameter", type=float, default=0.80, help="m, diameter lingkaran")
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--tunda", type=float, default=0.0, help="detik (waktu simulasi) menunggu sebelum mulai")
    ap.add_argument("--out", default="hasil")
    ap.add_argument("--world", default=None, help="nama world, default uji_<test>")
    ap.add_argument("--model", default="robot4wd")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        selftest()
    else:
        if not a.test:
            ap.error("--test wajib")
        a.world = a.world or f"uji_{a.test}"
        run(a)
