"""!!! DATA SINTETIS UNTUK MENGUJI KODE SAJA -- BUKAN HASIL UKUR TANKBOT !!!
Dilarang dikumpulkan sebagai data Bagian D (soal melarang data Bagian D yang dikarang).
Dipakai notebook hanya jika data/tankbot_raw.csv belum ada (mode DEMO)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import numpy as np
import pandas as pd

rng = np.random.default_rng(1)
rows = []
kL, kR, d0, b = 0.0036, 0.0036 * 1.02, 60.0, 0.22


def straight(pwm, trim, V):
    from tankbot.kinematics import TrackCal
    from tankbot.part_d import sim_straight
    cal = TrackCal(kL, kR, d0, d0, b)
    return sim_straight(cal, pwm, trim, 3.0, V, 7.4)


for test, trim in (("straight_trim0", 0.0), ("straight_trim", -3.0)):
    for i in range(1, 7):
        V = rng.normal(7.3, 0.1)
        s, h = straight(150, trim, V)
        rows.append(dict(test=test, trial=i, side_cm=round(s * 1.0 + rng.normal(0, 3), 1),
                         heading_deg=round(h + rng.normal(0, 0.8), 1), battery_v=round(V, 2), trim=trim,
                         pwm_cmd=150, duration_s="", floor="keramik", speed_level="medium",
                         notes="SYNTHETIC-TEST-ONLY"))
for i in range(1, 6):
    V = rng.normal(7.3, 0.1)
    th = (kL * (150 - d0) + kR * (150 - d0)) / b * 1.5 * 180 / np.pi
    rows.append(dict(test="spin", trial=i, side_cm="", heading_deg=round(th * 0.93 + rng.normal(0, 4), 1),
                     battery_v=round(V, 2), trim=0.0, pwm_cmd=150, duration_s=1.5, floor="keramik",
                     speed_level="medium", notes="SYNTHETIC-TEST-ONLY"))
out = os.path.join(os.path.dirname(__file__), "SYNTHETIC_ONLY_tankbot_raw.csv")
pd.DataFrame(rows).to_csv(out, index=False)
pd.DataFrame([dict(kL=kL, kR=kR, d0L=d0, d0R=d0, b=b, NOTE="SYNTHETIC-TEST-ONLY")]).to_csv(
    os.path.join(os.path.dirname(__file__), "SYNTHETIC_ONLY_calibration.csv"), index=False)
print("written", out)
