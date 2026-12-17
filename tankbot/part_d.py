"""Bagian D: kalibrasi, simulasi yang cocok dengan tes nyata, statistik, uji konsistensi D4.

FORMAT CSV MENTAH (data/tankbot_raw.csv), satu baris per percobaan:
  test        : straight_trim0 | spin | repeat | straight_trim
  trial       : nomor percobaan (1,2,...)
  side_cm     : simpangan lateral di 3 m (cm, kiri = +) untuk tes lurus; kosong untuk spin
  heading_deg : sudut arah akhir (deg, CCW = +). Untuk spin = sudut putar yang tercapai
  battery_v   : tegangan baterai (V)
  trim        : nilai trim (satuan PWM)
  pwm_cmd     : PWM perintah (sama kiri & kanan sebelum trim)
  duration_s  : durasi perintah (wajib untuk spin)
  floor, speed_level, notes : teks bebas
"""
from dataclasses import dataclass, asdict
import numpy as np
import pandas as pd
from scipy.stats import t as tdist
from .kinematics import TrackCal, track_speed

TRIM_MODE = "right_plus"
# ASUMSI cara trim bekerja: 'right_plus' -> PWM kanan += trim, PWM kiri -= trim.
# GANTI sesuai firmware Enrichment 1 (mis. trim hanya pada satu sisi).


def apply_trim(pwm, trim, mode=TRIM_MODE):
    if mode == "right_plus":
        return pwm - trim, pwm + trim
    if mode == "right_only":
        return pwm, pwm + trim
    raise ValueError(mode)


def load_raw(path):
    df = pd.read_csv(path)
    need = {"test", "trial", "heading_deg", "battery_v", "trim", "pwm_cmd"}
    miss = need - set(df.columns)
    if miss:
        raise ValueError(f"Kolom CSV kurang: {miss}")
    return df


def load_cal(path):
    row = pd.read_csv(path).iloc[0]
    return TrackCal(kL=row.kL, kR=row.kR, d0L=row.d0L, d0R=row.d0R, b=row.b)


def fit_k_d0(pwm, v):
    """Regresi linear v = k*(pwm - d0) dari data (PWM, kecepatan terukur) satu trek. Return k, d0, R^2."""
    pwm, v = np.asarray(pwm, float), np.asarray(v, float)
    A = np.vstack([pwm, np.ones_like(pwm)]).T
    (k, c), *_ = np.linalg.lstsq(A, v, rcond=None)
    pred = A @ np.array([k, c])
    r2 = 1 - ((v - pred) ** 2).sum() / ((v - v.mean()) ** 2).sum()
    return k, -c / k, r2


def b_from_spin(spin_df, cal: TrackCal):
    """Lebar trek efektif: b = (vL + vR) * T / theta, per percobaan putar, lalu dirata-rata.
    (putar di tempat: trek kiri mundur, kanan maju dengan PWM sama)."""
    out = []
    for _, r in spin_df.iterrows():
        vr = track_speed(r.pwm_cmd, cal.kR, cal.d0R)
        vl = track_speed(r.pwm_cmd, cal.kL, cal.d0L)
        th = np.deg2rad(abs(r.heading_deg))
        out.append((vl + vr) * r.duration_s / th)
    return float(np.mean(out)), np.array(out)


def ci95(x):
    x = np.asarray(x, float)
    n = len(x)
    m = x.mean()
    s = x.std(ddof=1) if n > 1 else np.nan
    h = tdist.ppf(0.975, n - 1) * s / np.sqrt(n) if n > 1 else np.nan   # n=5 -> 2.776
    return dict(n=n, mean=m, s=s, lo=m - h, hi=m + h, half=h)


# ---------------- Simulasi ----------------
def _volt_scale(battery_v, vref):
    return 1.0 if (vref is None or battery_v is None or np.isnan(battery_v)) else battery_v / vref


def sim_straight(cal: TrackCal, pwm, trim=0.0, dist=3.0, battery_v=None, vref=None):
    """Garis lurus sejauh `dist` m ke depan (komponen x): kembalikan (lateral cm, sudut arah deg)
    memakai busur lingkaran eksak. Opsi: k dikali V/Vref (perbaikan model baterai)."""
    s = _volt_scale(battery_v, vref)
    pl, pr = apply_trim(pwm, trim)
    vl = track_speed(pl, cal.kL * s, cal.d0L)
    vr = track_speed(pr, cal.kR * s, cal.d0R)
    v, w = (vl + vr) / 2, (vr - vl) / cal.b
    if abs(w) < 1e-12:
        return 0.0, 0.0
    R = v / w
    th = np.arcsin(np.clip(dist / R, -1, 1))        # sudut saat x = dist
    return float(R * (1 - np.cos(th)) * 100), float(np.rad2deg(th))


def sim_spin(cal: TrackCal, pwm, duration, battery_v=None, vref=None):
    s = _volt_scale(battery_v, vref)
    vr = track_speed(pwm, cal.kR * s, cal.d0R)
    vl = track_speed(pwm, cal.kL * s, cal.d0L)
    return float(np.rad2deg((vl + vr) / cal.b * duration))


def comparison_table(raw, cal: TrackCal, use_voltage=False, dist=3.0):
    """Tabel perbandingan pengukuran vs simulasi (Tabel 2 pada soal). Return DataFrame."""
    rows = []
    d0 = raw[raw.test == "straight_trim0"]
    vref = d0.battery_v.mean() if use_voltage else None

    def sim_mean(df, f):
        return float(np.mean([f(r) for _, r in df.iterrows()]))

    def add(name, meas, sim):
        c = ci95(meas)
        rows.append(dict(besaran=name, n=c["n"], mean=c["mean"], s=c["s"], ci_lo=c["lo"], ci_hi=c["hi"],
                         sim=sim, selisih=sim - c["mean"], sim_dalam_CI=bool(c["lo"] <= sim <= c["hi"])))

    if len(d0):
        sim_side = sim_mean(d0, lambda r: sim_straight(cal, r.pwm_cmd, r.trim, dist, r.battery_v, vref)[0])
        sim_head = sim_mean(d0, lambda r: sim_straight(cal, r.pwm_cmd, r.trim, dist, r.battery_v, vref)[1])
        if d0.side_cm.notna().any():
            add("Sisi pada 3 m, trim 0 (cm)", d0.side_cm.dropna(), sim_side)
        add("Sudut arah pada 3 m, trim 0 (deg)", d0.heading_deg, sim_head)
    dt_ = raw[raw.test == "straight_trim"]
    if len(dt_):
        s_ = sim_mean(dt_, lambda r: sim_straight(cal, r.pwm_cmd, r.trim, dist, r.battery_v, vref)[0])
        h_ = sim_mean(dt_, lambda r: sim_straight(cal, r.pwm_cmd, r.trim, dist, r.battery_v, vref)[1])
        if dt_.side_cm.notna().any():
            add(f"Sisi dgn trim (cm), trim={dt_.trim.mean():g}", dt_.side_cm.dropna(), s_)
        add(f"Sudut arah dgn trim (deg), trim={dt_.trim.mean():g}", dt_.heading_deg, h_)
    sp = raw[raw.test == "spin"]
    if len(sp):
        a = sim_mean(sp, lambda r: sim_spin(cal, r.pwm_cmd, r.duration_s, r.battery_v, vref))
        add("Sudut putar pada perintah putar tetap (deg)", sp.heading_deg.abs(), abs(a))
    return pd.DataFrame(rows)


def format_table(tab):
    out = pd.DataFrame({
        "Besaran": tab.besaran,
        "Pengukuran (rerata ± s, n)": [f"{r['mean']:.2f} ± {r['s']:.2f} (n={r['n']})" for _, r in tab.iterrows()],
        "CI 95%": [f"[{r.ci_lo:.2f}, {r.ci_hi:.2f}]" for _, r in tab.iterrows()],
        "Simulasi": [f"{x:.2f}" for x in tab.sim],
        "Selisih": [f"{x:+.2f}" for x in tab.selisih],
        "Sim dalam CI?": ["ya" if x else "tidak" for x in tab.sim_dalam_CI]})
    return out


# ---------------- D4 ----------------
def consistency_d4(raw, cal: TrackCal, dist=3.0):
    """(a) epsilon tersirat dari galat arah terukur pada 3 m: eps = theta*b/s.  (b) eps dari k kiri/kanan."""
    d0 = raw[raw.test == "straight_trim0"]
    eps_i = np.deg2rad(d0.heading_deg.values) * cal.b / dist
    c = ci95(eps_i)
    pwm = d0.pwm_cmd.mean()
    vl = track_speed(pwm, cal.kL, cal.d0L)
    vr = track_speed(pwm, cal.kR, cal.d0R)
    eps_k = (vr - vl) / ((vr + vl) / 2)
    agree = c["lo"] <= eps_k <= c["hi"]
    lat_pred = eps_k * dist ** 2 / (2 * cal.b) * 100          # cm
    lat_meas = ci95(d0.side_cm.dropna()) if d0.side_cm.notna().any() else None
    return dict(eps_implied=c, eps_from_k=eps_k, agree=bool(agree), lateral_pred_cm=lat_pred,
                lateral_meas=lat_meas, ratio_kL_kR=cal.kL / cal.kR)
