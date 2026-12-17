"""Gambar hasil B3 Gazebo (hasil_b3/*.csv) dibanding notebook B3 (abstraksi sel). Menulis fig_b3_gazebo.png."""
import csv
import os
import sys

import matplotlib
if "matplotlib.pyplot" not in sys.modules:  # jangan ganti backend notebook
    matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from tankbot import planning as pl  # noqa: E402

D = os.path.join(HERE, "hasil_b3")
rows = lambda f: list(csv.DictReader(open(os.path.join(D, f))))  # noqa: E731
lin = np.array([[float(r["x"]), float(r["y"])] for r in rows("b3_lintasan.csv")])
ev = rows("b3_replan.csv")
ring = rows("b3_ringkasan.csv")[0]

grid = pl.make_warehouse(40)
plan = pl.search(pl.inflate(grid, 1), (2, 2), (37, 37), "astar")
true_grid, _ = pl.place_hidden_obstacle(grid, plan["path"], frac=.45, size=3)
nb = pl.follow_with_replanning(grid, true_grid, (2, 2), (37, 37), sense_r=4.0)
w = lambda cells: np.array([pl.grid_to_world(c) for c in cells])  # noqa: E731

fig, ax = plt.subplots(figsize=(6.4, 6.2))
img = np.ones(grid.shape + (3,))
img[grid == 1] = (.45, .45, .45)
img[(true_grid == 1) & (grid == 0)] = (.95, .5, .1)
ax.imshow(img, origin="lower", extent=(-3, 3, -3, 3))
p0, pn = w(plan["path"]), w(nb["executed"])
ax.plot(p0[:, 0], p0[:, 1], "--", color="#257de0", lw=1.5, label="A* awal (peta tanpa palet)")
ax.plot(pn[:, 0], pn[:, 1], "-", color="0.35", lw=1.2, label=f"notebook B3 (sel), replan {len(nb['events'])}x")
ax.plot(lin[:, 0], lin[:, 1], "-", color="#f47230", lw=2.2, label=f"Gazebo (fisika + lidar), replan {len(ev)}x")
for i, e in enumerate(ev):
    ax.plot(float(e["x"]), float(e["y"]), "^", color="#8b2be2", ms=8, mec="white", label="Gazebo: deteksi + replan" if i == 0 else None)
ax.plot(*pl.grid_to_world((2, 2)), "o", color="#1a9e3a", ms=9, label="awal")
ax.plot(*pl.grid_to_world((37, 37)), "*", color="#d62728", ms=13, label="tujuan")
ax.set_xlabel("x dunia (m)")
ax.set_ylabel("y dunia (m)")
ax.set_title(f"B3 di Gazebo: tercapai, tempuh {float(ring['jarak_tempuh_m']):.2f} m, "
             f"galat akhir {float(ring['galat_akhir_cm']):.1f} cm", fontsize=9)
ax.legend(fontsize=7, loc="upper left", framealpha=.9)
ax.text(-.075, -.225, "palet", fontsize=7, ha="center", va="center", color="white", fontweight="bold")
fig.tight_layout()
fig.savefig(os.path.join(HERE, "fig_b3_gazebo.png"), dpi=160)
plt.close(fig)
print("tulis fig_b3_gazebo.png")
