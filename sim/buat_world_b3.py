"""Buat world_b3.sdf: gudang B3 (grid 40 x 40 sel, 0,15 m/sel, arena 6 x 6 m) untuk uji perencanaan jalur di Gazebo.

Peta diambil dari tankbot/planning.py (make_warehouse) sehingga sama persis dengan notebook B3:
  - dinding dan enam rak = rintangan yang ADA di peta robot (abu-abu);
  - palet 3 x 3 sel (oranye) = rintangan yang TIDAK ada di peta, diletakkan di jalur A* awal
    (place_hidden_obstacle, frac 0,45), sama seperti B3(c);
  - marka: awal hijau, tujuan merah, jalur A* awal biru (visual saja).
Robot = chassis 4WD yang sama dengan uji gerak (gesekan samping 0,3) DITAMBAH lidar 2D rancangan
(Bagian A: LiDAR adalah usulan desain), dipasang di posisi bingkai {L}: 0,08 m di depan, 0,038 m di atas {R}.

    python buat_world_b3.py      # menulis world_b3.sdf
"""
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from tankbot import planning as pl  # noqa: E402
from buat_world import SRC, TRUTH, strip  # noqa: E402

RES, N, ARENA = 0.15, 40, 6.0
START, GOAL = (2, 2), (37, 37)
H_RAK, H_PALET = 0.40, 0.30  # tinggi (m), di atas lidar (z = 0,081 m)


def rects(mask):
    """Gabungkan sel terisi menjadi persegi panjang (run per baris, lalu gabung baris identik)."""
    runs = {}
    for y in range(mask.shape[0]):
        x = 0
        while x < mask.shape[1]:
            if mask[y, x]:
                x0 = x
                while x < mask.shape[1] and mask[y, x]:
                    x += 1
                runs.setdefault((x0, x - 1), []).append(y)
            else:
                x += 1
    out = []
    for (x0, x1), ys in runs.items():
        y0 = ys[0]
        for a, b in zip(ys, ys[1:] + [None]):
            if b != a + 1:
                out.append((x0, x1, y0, a))
                y0 = b
    return out


def box_model(name, cells, h, color):
    links = []
    for i, (x0, x1, y0, y1) in enumerate(rects(cells)):
        cx, cy = (x0 + x1 + 1) / 2 * RES - ARENA / 2, (y0 + y1 + 1) / 2 * RES - ARENA / 2
        sx, sy = (x1 - x0 + 1) * RES, (y1 - y0 + 1) * RES
        g = f"<geometry><box><size>{sx:.3f} {sy:.3f} {h}</size></box></geometry>"
        links.append(f'        <collision name="c{i}"><pose>{cx:.4f} {cy:.4f} {h / 2} 0 0 0</pose>{g}</collision>\n'
                     f'        <visual name="v{i}"><pose>{cx:.4f} {cy:.4f} {h / 2} 0 0 0</pose>{g}'
                     f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>\n')
    return (f'    <model name="{name}">\n      <static>true</static>\n      <link name="link">\n'
            + "".join(links) + "      </link>\n    </model>\n")


def build():
    grid = pl.make_warehouse(N)
    plan = pl.search(pl.inflate(grid, 1), START, GOAL, "astar")
    true_grid, _ = pl.place_hidden_obstacle(grid, plan["path"], frac=.45, size=3)
    s = open(SRC, encoding="utf-8").read()
    s = re.sub(r"<!--.*?-->\s*", "", s, count=1, flags=re.S)
    s = re.sub(r'[ \t]*<model name="(wall|obstacle)_\w+">.*?</model>\n', "", s, flags=re.S)
    s = re.sub(r'[ \t]*<!-- Dunia 1:.*?-->\n', "", s)
    # lidar rancangan dipindah ke bingkai {L} dan dibuat kecil (hitam), tidak lagi di tengah pelat
    s = re.sub(r'[ \t]*<!-- LIDAR SIMULASI.*?-->\n', "", s, flags=re.S)
    s = s.replace("<link name=\"lidar_link\">\n        <pose>0 0 0.0810 0 0 0</pose>",
                  "<link name=\"lidar_link\">\n        <pose>0.08 0 0.0810 0 0 0</pose>")
    s = s.replace("<radius>0.025</radius><length>0.030</length>", "<radius>0.018</radius><length>0.020</length>")
    s = s.replace("<ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material>\n        </visual>\n        <sensor",
                  "<ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>\n        </visual>\n        <sensor")
    assert "<pose>0.08 0 0.0810" in s and "0.1 0.1 0.1 1" in s, "lidar tidak terpindah"
    head, robot = s.split('<model name="robot4wd">')
    old = "<mu>1.0</mu><mu2>1.0</mu2>"
    assert robot.count(old) == 4
    robot = robot.replace(old, "<mu>0.3</mu><mu2>1.0</mu2><fdir1>0 0 1</fdir1>")
    robot = robot.replace('      <plugin filename="ignition-gazebo-joint-state-publisher-system"',
                          TRUTH + '      <plugin filename="ignition-gazebo-joint-state-publisher-system"')
    x0, y0 = pl.grid_to_world(START)
    robot = robot.replace("<pose>0 0 0 0 0 0</pose>", f"<pose>{x0:.3f} {y0:.3f} 0 0 0 0</pose>", 1)
    s = head + '<model name="robot4wd">' + robot
    s = s.replace('<world name="robot4wd_world">', '<world name="uji_b3">')
    path = [pl.grid_to_world(c) for c in plan["path"]]
    mark = [strip(*pl.grid_to_world(START), 0, .12, .12, "0.1 0.7 0.1 1", "awal"),
            strip(*pl.grid_to_world(GOAL), 0, .12, .12, "0.9 0.1 0.1 1", "tujuan")]
    for i, (a, b) in enumerate(zip(path, path[1:])):
        d = b - a
        mark.append(strip(*(a + b) / 2, float(__import__("math").atan2(d[1], d[0])),
                          float((d @ d) ** .5) + .01, 0.015, "0.1 0.4 0.9 1", f"jalur_{i}"))
    world_add = (box_model("rak_dan_dinding", grid == 1, H_RAK, "0.45 0.45 0.45 1")
                 + box_model("palet_tak_terpeta", (true_grid == 1) & (grid == 0), H_PALET, "0.95 0.5 0.1 1")
                 + '    <model name="marka">\n      <static>true</static>\n      <link name="link">\n'
                 + "".join(mark) + "      </link>\n    </model>\n\n")
    s = s.replace('    <model name="robot4wd">', world_add + '    <model name="robot4wd">', 1)
    note = ("<!-- Uji B3 (perencanaan jalur + replanning). Dibuat oleh buat_world_b3.py dari robot4wd_optionA_world.sdf\n"
            "     dan tankbot/planning.py. Abu-abu = di peta, oranye = palet tak terpeta. Jalankan: ./run_b3.sh -->\n")
    return s.replace("<sdf version", note + "<sdf version", 1)


if __name__ == "__main__":
    with open("world_b3.sdf", "w", encoding="utf-8", newline="\n") as f:
        f.write(build())
    print("tulis world_b3.sdf")
