"""Bandingkan pengukuran robot asli dengan hasil Gazebo (hasil/ringkasan_*.csv).

Ukuran (cm): x = simpangan samping titik berhenti dari titik tujuan, y = selisih jarak tempuh,
z = sqrt(x^2 + y^2) (sisi miring), sudut = atan2(|x|, |y|) dari arah maju.
Keluaran: banding_per_percobaan.csv, banding_ringkasan.csv, fig_lintasan_gazebo.png, fig_titik_akhir.png

    python analisis_banding.py
"""
import csv
import math
import statistics as st

import os

import matplotlib

import sys

if "matplotlib.pyplot" not in sys.modules:  # jangan ganti backend notebook
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from tankbot import kinematics as kn  # noqa: E402

TESTS = ("lurus", "putar", "lingkaran")
JUDUL = {"lurus": "Lurus 3 m", "putar": "Putar 360° di tempat", "lingkaran": "Lingkaran Ø 80 cm"}
T_95 = {5: 2.776}  # t(0,975; n-1)
REAL_C, SIM_C, INK, INK2 = "#257de0", "#f47230", "#191919", "#666666"

# Robot asli: (percobaan, x, y). y None = "–" di catatan tim: tidak ada selisih jarak (berhenti tepat di jarak tujuan), = 0.
REAL = {"lurus": [(1, 12, None), (2, 9, None), (3, 0.5, 1.3), (4, 4.5, 3), (5, 8, None)],
        "putar": [(1, 1.4, 11.2), (2, 2.5, 5.2), (3, 3, 5.1), (4, 4.8, 6.8), (5, 1.8, 6)],
        "lingkaran": [(1, 3, None), (2, 7.4, 2), (3, 7.25, None), (4, -7.25, 2.2), (5, 10, 3.5)]}


def sudut_arah(x_cm, s_cm=300.0):
    """Estimasi sudut arah akhir tes lurus (derajat) dari simpangan samping: busur kelengkungan tetap (model D4)
    memberi x = eps*s^2/(2b) dan theta = eps*s/b, jadi theta = 2x/s. Bukan hasil ukur langsung."""
    return math.degrees(2 * x_cm / s_cm)


# Perintah setara firmware robot nyata (01_forward_3m.ino, 02_spin_in_place.ino, 03_circle_d_80cm.ino): kecepatan rata-rata
# = target / durasi perintah, karena peta PWM -> kecepatan belum diukur. Gazebo dijalankan dengan nilai yang sama.
V_LURUS, W_PUTAR, V_LINGKARAN = 3.0 / 5.77, 2 * math.pi / 2.05, math.pi * 0.80 / 4.75


def sim_python(v=V_LURUS, w=W_PUTAR, dt=0.01):
    """Model B1 (tankbot/kinematics.py, b = 0,188 m, tanpa kalibrasi) dengan perintah terbuka yang sama dengan
    robot nyata dan Gazebo. Return: sisi (cm) dan sudut arah (deg) pada 3 m, sudut putar (deg) untuk putar 2*pi/w s."""
    n = int(round(3.0 / v / dt))
    P = kn.simulate([0, 0, 0], np.full(n, v), np.zeros(n), dt)
    m = int(round(2 * math.pi / w / dt))
    S = kn.simulate([0, 0, 0], np.zeros(m), np.full(m, w), 2 * math.pi / w / m)  # durasi tepat 2*pi/w
    return dict(sisi_cm=100 * P[-1, 1], arah_deg=math.degrees(P[-1, 2]), jarak_m=P[-1, 0],
                putar_deg=math.degrees(S[-1, 2]))


def perbaikan_epsilon(v=V_LURUS, dt=0.01, s_m=3.0):
    """D5(c): model B1 + rasio kecepatan sisi eps (v_R - v_L = eps*v, jadi w = eps*v/b).
    eps dikalibrasi dari tes lurus percobaan ganjil (eps = 2*b*mean|x|/s^2, model D4) lalu diuji pada percobaan genap,
    agar tidak sirkular. Return baris CSV: model, eps (%), sisi prediksi (cm), rerata |x| uji, galat rerata, RMSE uji."""
    b = 0.188  # jarak roda dari SDF, sama dengan B1
    lat = {n: abs(x) for n, x, _ in REAL["lurus"]}
    kal, uji = [lat[n] for n in (1, 3, 5)], [lat[n] for n in (2, 4)]
    n = int(round(s_m / v / dt))
    rows = []
    for nama, eps in (("B1 tanpa perbaikan", 0.0), ("B1 + eps dari percobaan 1, 3, 5", 2 * b * st.mean(kal) / 100 / s_m ** 2)):
        P = kn.simulate([0, 0, 0], np.full(n, v), np.full(n, eps * v / b), dt)
        sisi = 100 * abs(P[-1, 1])
        rmse = math.sqrt(st.mean((u - sisi) ** 2 for u in uji))
        rows.append([nama, round(100 * eps, 3), round(sisi, 2), round(st.mean(uji), 2),
                     round(st.mean(uji) - sisi, 2), round(rmse, 2)])
    assert rows[0][2] < 0.01  # tanpa eps model harus lurus sempurna
    return rows


def ukur(x, y):
    return math.hypot(x, y), math.degrees(math.atan2(abs(x), abs(y)))


def ringkas(v):
    n, m, s = len(v), st.mean(v), st.stdev(v)
    h = T_95[n] * s / math.sqrt(n)
    return m, s, m - h, m + h


def sim_rows(test):
    return [r for r in csv.DictReader(open(f"hasil/ringkasan_{test}.csv")) if r["source"] == "truth"]


def main():
    per, ring = [], []
    for t in TESTS:
        sim = sim_rows(t)
        for (n, x, y), s in zip(REAL[t], sim):
            z, a = ukur(x, y or 0.0)
            per.append([t, n, x, "" if y is None else y, round(z, 2), round(a, 1),
                        round(sudut_arah(x), 2) if t == "lurus" else "",
                        round(float(s["x_cm"]), 2), round(float(s["y_cm"]), 2), round(float(s["z_cm"]), 2),
                        round(float(s["heading_deg"]), 2), s["diameter_cm"] and round(float(s["diameter_cm"]), 1)])
        komponen = {"|x| samping (cm)": ([abs(x) for _, x, _ in REAL[t]], [abs(float(s["x_cm"])) for s in sim]),
                    "|y| jarak (cm)": ([abs(y or 0) for *_, y in REAL[t]], [abs(float(s["y_cm"])) for s in sim]),
                    "z sisi miring (cm)": ([ukur(x, y or 0)[0] for _, x, y in REAL[t]], [float(s["z_cm"]) for s in sim])}
        if t == "lurus":
            komponen["sudut arah θ (°)"] = ([sudut_arah(abs(x)) for _, x, _ in REAL[t]],
                                            [abs(float(s["heading_deg"])) for s in sim])
        for nama, (r, s) in komponen.items():
            m, sd, lo, hi = ringkas(r)
            sm = st.mean(s)
            ring.append([t, nama, round(m, 2), round(sd, 2), round(lo, 2), round(hi, 2), round(sm, 2),
                         round(st.stdev(s), 3), round(sm - m, 2), "ya" if lo <= sm <= hi else "tidak"])
    with open("banding_per_percobaan.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["uji", "percobaan", "real_x_cm", "real_y_cm", "real_z_cm", "real_sudut_deg", "real_sudut_arah_deg",
                    "sim_x_cm", "sim_y_cm", "sim_z_cm", "sim_heading_deg", "sim_diameter_cm"])
        w.writerows(per)
    with open("banding_ringkasan.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["uji", "besaran", "real_rerata", "real_s", "ci95_bawah", "ci95_atas", "sim_rerata", "sim_s",
                    "selisih_sim_min_real", "sim_di_dalam_ci"])
        w.writerows(ring)
    # Tabel format soal (D3): besaran | pengukuran | simulasi Python B1 | Gazebo | selisih
    py = sim_python()
    sim_l, sim_p = sim_rows("lurus"), sim_rows("putar")
    sisi, arah = [abs(x) for _, x, _ in REAL["lurus"]], [sudut_arah(abs(x)) for _, x, _ in REAL["lurus"]]
    soal = []
    for nama, real, pyv, gz in [
            ("Sisi pada 3 m, trim 0 (cm)", sisi, abs(py["sisi_cm"]), st.mean(abs(float(s["x_cm"])) for s in sim_l)),
            ("Sudut arah pada 3 m, trim 0 (°)", arah, abs(py["arah_deg"]), st.mean(abs(float(s["heading_deg"])) for s in sim_l))]:
        m, sd, lo, hi = ringkas(real)
        soal.append([nama, round(m, 2), round(sd, 2), len(real), round(lo, 2), round(hi, 2), round(pyv, 2), round(gz, 2),
                     round(pyv - m, 2), round(gz - m, 2), "ya" if lo <= pyv <= hi else "tidak", "ya" if lo <= gz <= hi else "tidak"])
    soal.append(["Sisi dan sudut arah dengan trim", "", "", 0, "", "", "", "", "", "", "", ""])
    gz_putar = st.mean(float(s["heading_deg"]) for s in sim_p)
    soal.append(["Sudut putar pada perintah putar tetap (°)", 360.0, "", 5, "", "", round(py["putar_deg"], 2),
                 round(gz_putar, 2), round(py["putar_deg"] - 360, 2), round(gz_putar - 360, 2), "", ""])
    with open("banding_soal.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["besaran", "nyata_rerata", "nyata_s", "n", "ci95_bawah", "ci95_atas", "python_b1", "gazebo",
                    "selisih_python", "selisih_gazebo", "python_di_ci", "gazebo_di_ci"])
        w.writerows(soal)
    with open("perbaikan_d5.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["model", "eps_persen", "sisi_prediksi_cm", "uji_rerata_cm", "galat_rerata_cm", "rmse_uji_cm"])
        w.writerows(perbaikan_epsilon())
    for r in ring + soal:
        print(r)
    plot_lintasan()
    plot_titik_akhir()


def gaya(ax, xl, yl):
    ax.set_xlabel(xl, color=INK2)
    ax.set_ylabel(yl, color=INK2)
    ax.grid(color="#e6e6e6", lw=0.8)
    ax.set_axisbelow(True)
    for sp in ax.spines.values():
        sp.set_color("#cccccc")
    ax.tick_params(colors=INK2)


def plot_lintasan():
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.4))
    for ax, t in zip(axs, TESTS):
        rows = [r for r in csv.DictReader(open(f"hasil/{t}_1.csv")) if r["source"] == "truth"]
        p = [(float(r["x_m"]), float(r["y_m"])) for r in rows]
        if t == "lurus":
            ax.plot([0, 3], [0, 0], color=INK2, lw=1, ls="--", label="lintasan target")
        elif t == "lingkaran":
            a = [i / 100 * 2 * math.pi for i in range(101)]
            ax.plot([0.4 * math.sin(u) for u in a], [0.4 - 0.4 * math.cos(u) for u in a], color=INK2, lw=1, ls="--",
                    label="lintasan target")
        ax.plot(*zip(*p), color=SIM_C, lw=2, label="robot di Gazebo (/truth)")
        ax.plot(*p[0], "o", ms=8, color=INK, mfc="white", label="awal")
        ax.plot(*p[-1], "s", ms=8, color=SIM_C, mec="white", label="berhenti")
        ax.set_title(JUDUL[t], color=INK, fontsize=11)
        ax.set_aspect("equal", adjustable="datalim")
        gaya(ax, "x dunia (m)", "y dunia (m)")
        if t == "putar":
            ax.set_xlim(-0.15, 0.25)
            ax.annotate(f"bergeser {math.hypot(*p[-1]) * 100:.1f} cm", p[-1], (0.02, 0.08), color=INK,
                        fontsize=9, arrowprops={"arrowstyle": "-", "color": INK2})
    axs[0].legend(fontsize=8, frameon=False, loc="upper left")
    fig.tight_layout()
    fig.savefig("fig_lintasan_gazebo.png", dpi=150)
    plt.close(fig)


def plot_titik_akhir():
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.6))
    for ax, t in zip(axs, TESTS):
        sim = sim_rows(t)
        ax.axhline(0, color="#bbbbbb", lw=0.8)
        ax.axvline(0, color="#bbbbbb", lw=0.8)
        ax.plot(0, 0, "+", ms=14, mew=2, color=INK, label="titik tujuan")
        rx = [x for _, x, _ in REAL[t]]
        ry = [y or 0 for *_, y in REAL[t]]
        ax.scatter(rx, ry, s=70, color=REAL_C, edgecolor="white", lw=1.5, zorder=3, label="robot asli (5 percobaan)")
        for (n, x, y) in REAL[t]:
            ax.annotate(str(n), (x, y or 0), (5, 5), textcoords="offset points", fontsize=8, color=INK2)
        ax.scatter([float(s["x_cm"]) for s in sim], [float(s["y_cm"]) for s in sim], s=70, marker="D", color=SIM_C,
                   edgecolor="white", lw=1.5, zorder=4, label="Gazebo (5 percobaan)")
        lim = max(12.5, max(map(abs, rx + ry)) + 2)
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal")
        ax.set_title(JUDUL[t], color=INK, fontsize=11)
        gaya(ax, "x = simpangan samping (cm)", "y = selisih jarak tempuh (cm)")
    axs[0].legend(fontsize=8, frameon=False, loc="lower left")
    fig.tight_layout()
    fig.savefig("fig_titik_akhir.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
