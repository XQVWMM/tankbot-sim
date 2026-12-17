"""Buat 3 world Gazebo (lurus 3 m, putar 360 derajat, lingkaran diameter 80 cm) dari robot4wd_optionA_world.sdf.

Chassis (pelat, motor, roda, massa, inersia) diambil apa adanya. Yang diubah:
  - lidar dihapus (robot asli tidak punya lidar), dinding dan rintangan dihapus;
  - gesekan roda: samping (sumbu gandar) = --mu-lat, gelinding = 1.0, agar skid-steer bisa berbelok;
  - ditambah plugin OdometryPublisher (topik /truth = pose sebenarnya) dan marka lantai (visual saja, tanpa tumbukan).

    python buat_world.py            # menulis world_lurus.sdf, world_putar.sdf, world_lingkaran.sdf
"""
import argparse
import math
import re

SRC = "robot4wd_optionA_world.sdf"
TRUTH = """      <plugin filename="ignition-gazebo-odometry-publisher-system" name="ignition::gazebo::systems::OdometryPublisher">
        <odom_topic>truth</odom_topic><odom_frame>world</odom_frame><robot_base_frame>base_link</robot_base_frame>
        <odom_publish_frequency>50</odom_publish_frequency><dimensions>2</dimensions>
      </plugin>
"""
MARK_COLOR = {"lurus": "0.1 0.4 0.9 1", "start": "0.1 0.7 0.1 1", "target": "0.9 0.1 0.1 1"}


def strip(x, y, yaw, length, width, color, name):
    return (f'        <visual name="{name}"><pose>{x:.4f} {y:.4f} 0.0005 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{length:.4f} {width} 0.001</size></box></geometry>'
            f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>\n')


def markers(test, diameter):
    """Marka lantai: titik awal (hijau), lintasan target (biru), titik tujuan (merah)."""
    v = [strip(0, 0, 0, 0.06, 0.06, MARK_COLOR["start"], "start")]
    if test == "lurus":
        v.append(strip(1.5, 0, 0, 3.0, 0.01, MARK_COLOR["lurus"], "garis"))
        v.append(strip(3.0, 0, 0, 0.06, 0.06, MARK_COLOR["target"], "tujuan"))
    elif test == "putar":
        v.append(strip(0, 0, 0, 0.30, 0.01, MARK_COLOR["lurus"], "sumbu_x"))
        v.append(strip(0, 0, math.pi / 2, 0.30, 0.01, MARK_COLOR["lurus"], "sumbu_y"))
    else:  # lingkaran: berbelok ke kiri, pusat di (0, r)
        r, n = diameter / 2, 72
        seg = 2 * math.pi * r / n * 1.05
        for i in range(n):
            a = 2 * math.pi * (i + 0.5) / n
            v.append(strip(r * math.sin(a), r - r * math.cos(a), a, seg, 0.01, MARK_COLOR["lurus"], f"busur_{i}"))
        v.append(strip(0, r, 0, 0.03, 0.03, MARK_COLOR["target"], "pusat"))
    return ('    <model name="marka">\n      <static>true</static>\n      <link name="link">\n'
            + "".join(v) + "      </link>\n    </model>\n")


def build(test, mu_lat, diameter, isotropic=False):
    s = open(SRC, encoding="utf-8").read()
    s = re.sub(r"<!--.*?-->\s*", "", s, count=1, flags=re.S)  # komentar kepala file asal
    s = re.sub(r'[ \t]*<model name="(wall|obstacle)_\w+">.*?</model>\n', "", s, flags=re.S)
    s = re.sub(r'[ \t]*<!-- Dunia 1:.*?-->\n', "", s)
    s = re.sub(r'[ \t]*<!-- LIDAR SIMULASI.*?<joint name="lidar_joint".*?</joint>\n', "", s, flags=re.S)
    assert "lidar" not in s.lower(), "lidar masih ada"
    old = "<mu>1.0</mu><mu2>1.0</mu2>"
    head, robot = s.split('<model name="robot4wd">')
    assert robot.count(old) == 4
    robot = robot.replace(old, f"<mu>{mu_lat}</mu><mu2>{mu_lat}</mu2>" if isotropic
                          else f"<mu>{mu_lat}</mu><mu2>1.0</mu2><fdir1>0 0 1</fdir1>")
    robot = robot.replace('      <plugin filename="ignition-gazebo-joint-state-publisher-system"',
                          TRUTH + '      <plugin filename="ignition-gazebo-joint-state-publisher-system"')
    s = head + '<model name="robot4wd">' + robot
    s = s.replace('<world name="robot4wd_world">', f'<world name="uji_{test}">')
    s = s.replace("    <model name=\"robot4wd\">", markers(test, diameter) + "\n    <model name=\"robot4wd\">", 1)
    note = (f"<!-- Uji {test}. Dibuat oleh buat_world.py dari {SRC}: chassis sama, tanpa lidar/dinding/rintangan,\n"
            f"     gesekan roda samping mu={mu_lat} (fdir1 = sumbu gandar), gelinding mu2=1.0. Jalankan: ./run.sh {test} -->\n")
    return s.replace("<sdf version", note + "<sdf version", 1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mu-lat", default="0.3")
    ap.add_argument("--diameter", type=float, default=0.80)
    ap.add_argument("--prefix", default="world_")
    ap.add_argument("--isotropic", action="store_true", help="gesekan sama ke semua arah (untuk uji pembanding)")
    a = ap.parse_args()
    for t in ("lurus", "putar", "lingkaran"):
        with open(f"{a.prefix}{t}.sdf", "w", encoding="utf-8", newline="\n") as f:
            f.write(build(t, a.mu_lat, a.diameter, a.isotropic))
        print("tulis", f"{a.prefix}{t}.sdf")
