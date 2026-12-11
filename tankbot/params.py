"""Parameter bersama untuk seluruh tugas.

Sumber angka: robot4wd_optionA_world.sdf (spesifikasi kit + asumsi).
"""
import numpy as np

SEED = 8075041            # seed acak tetap (reproduksibilitas)

# --- Robot (dari SDF) ---
R_WHEEL = 0.0325          # m, diameter roda 65 mm (spesifikasi)
V_MAX = 0.71              # m/s, 208 RPM x r (tanpa beban) [GANTI dgn hasil ukur]
B_WHEEL = 0.188           # m, jarak geometris roda kiri-kanan (ASUMSI) 
W_MAX = 2 * V_MAX / B_WHEEL
V_CTRL = 0.30             # m/s, kecepatan jelajah untuk pengendali/rute (pilihan tim)

# --- Lidar (pilihan tim; SDF menaruhnya di x=0, di sini kita taruh di depan pusat) ---
LIDAR_OFFSET = np.array([0.08, 0.0, 0.038])   # x,y,z di bingkai {robot} (m)
LIDAR_RANGE = (0.12, 3.5)                      # m (SDF)
LIDAR_SIGMA = 0.01                             # m (SDF)

# --- Arena (SDF: dinding 6 x 6 m) ---
ARENA = 6.0
# Landmark (tiang) yang posisinya diketahui, 8 buah di dalam arena 
LANDMARKS = np.array([[-2.5, -2.5], [0.0, -2.8], [2.5, -2.5], [2.8, 0.0],
                      [2.5, 2.5], [0.0, 2.8], [-2.5, 2.5], [-2.8, 0.0]])

# --- Derau odometri (B4/B5) ---
SIGMA_D = 0.005           # sqrt(m): std derau per langkah = SIGMA_D*sqrt(|jarak roda|)
SIGMA_BIAS = 0.005        # 0,5 %: galat skala tetap per roda per lari (toleransi diameter roda)

# --- Sensor landmark (B5) ---
SIGMA_RANGE = 0.05        # m
SIGMA_BEARING = np.deg2rad(2.0)
MEAS_PERIOD = 0.5         # s, tiap berapa detik landmark diukur


def rng(seed=SEED):
    return np.random.default_rng(seed)
