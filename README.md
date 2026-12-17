# TankBot: Simulation, Localization, and Real-Robot Validation

Team Assignment 1 (COMP8075041). Modeling, simulation, and EKF localization of **TankBot**, a 4-wheel-drive skid-steer robot with two plates. It is built from an ESP32, **one DRV8833 motor driver (2 channels)**, and four DC motors: the two left motors are wired in parallel on one channel and the two right motors on the other. The robot has **no encoders**, so it runs open-loop (fixed PWM for a fixed time).

The project follows the cycle **model → simulate → build → validate**:

- **Parts A–C** are pure Python (NumPy / SciPy / Matplotlib / Pandas) in the notebook, with no ROS 2 and no Gazebo.
- **Part D and B3-in-Gazebo** use a separate Gazebo Fortress + ROS 2 Humble simulation (folder `sim/`) and compare it with 15 measured runs of the real robot.

## Hardware (real robot)

| Item | Value |
|---|---|
| Controller | ESP32 |
| Motor driver | 1 × DRV8833 (left pair on one channel, right pair on the other) |
| Motors | 4 × DC, 4WD skid-steer, no encoders |
| Motor supply | 7.3 V battery (motor driver) |
| ESP32 supply | 6 V battery (separate) |
| Trim | 0 in all runs |
| Track width in the model | b = 0.188 m (from the SDF; not measured on the robot) |

## What is in this repository

| Part | Topic | What is implemented |
|---|---|---|
| **A1** | System architecture | Five-layer diagram (sensing, perception, planning, control, actuation) |
| **A2** | Frames and poses | Homogeneous transforms for {world}, {robot}, {lidar}; inverse and composition checks (`T·T⁻¹ = I`) |
| **A3** | 3D orientation | Rotation matrix ↔ roll-pitch-yaw ↔ axis-angle ↔ unit quaternion; gimbal-lock demo |
| **A4** | Trajectory | Multi-segment quintic (rest-to-rest) profile, compared with a trapezoidal profile |
| **B1** | Kinematics | Differential-drive model, nonholonomic constraint check, track-slip factor `χ` (`b_eff = χ·b`) |
| **B2** | Motion control | Go-to-point, go-to-pose (polar coordinates), and waypoint-following controllers |
| **B3** | Path planning | 40×40 warehouse grid; A\*, Dijkstra, greedy best-first; replanning around an unmapped obstacle; same map run in Gazebo with lidar |
| **B4** | Noisy odometry | Monte Carlo (100 runs) on square and circle routes |
| **B5** | Localization | EKF with range-bearing landmarks; consistency checks (NEES, 2σ coverage) |
| **B6** | Mapping | Written discussion of EKF-SLAM / pose-graph SLAM (no implementation required) |
| **C1** | Risk analysis | Simulation experiments for track slip, sensor quantization, and lidar noise |
| **D** | Real-robot validation | 15 real runs (5 × straight 3 m, 5 × spin 360°, 5 × circle Ø 80 cm) vs Python model B1 and Gazebo; 95 % confidence intervals; consistency test; one model improvement |

## Repository layout

| Path | Content |
|---|---|
| `A1_Tim_Kode.ipynb` | Main notebook (A1–D5), with saved outputs |
| `tankbot/` | Python modules: `transforms`, `trajectory`, `kinematics`, `control`, `planning`, `odometry`, `ekf`, `part_d`, `params` |
| `sim/` | Gazebo + ROS 2 simulation: world files (`world_*.sdf`), run scripts, analysis, and results (`hasil/`, `hasil_b3/`) |
| `firmware/` | The three ESP32 programs (`.ino`) used on the real robot |
| `figures/` | Figures used in the notebook and report |
| `data/` | Templates for real-robot data (CSV) |
| `tests_fixtures/` | Unit tests and **synthetic** data (for testing the code only) |

## Selected results

### Simulation (Python, fixed seeds)

| Experiment | Result |
|---|---|
| Quintic trajectory (4 waypoints) | Peak speed 0.30 m/s, continuous acceleration |
| Motion control (3 scenarios) | Final position error below 2 cm in all cases |
| A\* vs Dijkstra (same optimal path, 9.18 m) | A\* expands **541** cells vs **960** for Dijkstra |
| Greedy best-first | 58 cells expanded, but 9.36 m (not optimal) |
| Unmapped obstacle | Detected, 2 replans, goal reached |
| B3 in Gazebo (lidar) | Goal reached with a final error of about 3 cm |
| Odometry drift (100 runs) | Final error 42.7 ± 25.9 cm (square), 23.7 ± 14.4 cm (circle) |
| EKF vs odometry only (50 runs) | Final RMSE 39.1 → **1.0 cm** (square), 30.7 → **1.1 cm** (circle) |

### Real robot vs Gazebo (Part D)

The real robot was driven open-loop by the ESP32 programs in `firmware/`, with fixed PWM and these durations: **5.77 s** (straight, PWM 151 on both sides), **2.05 s** (spin, PWM 203, opposite directions), and **4.75 s** (circle). Gazebo uses the equivalent average speeds (0.52 m/s; 3.06 rad/s; 0.53 m/s with 1.32 rad/s).

Distance from the end point to the target, `z` (cm), mean over 5 runs:

| Test | Real robot (mean ± SD) | Gazebo | Gazebo inside the real 95 % CI? |
|---|---|---|---|
| Straight 3 m | 7.16 ± 4.00 | 0.51 | no |
| Spin 360° | 7.51 ± 2.35 | 8.44 | yes |
| Circle Ø 80 cm | 7.22 ± 2.72 | 1.34 | no |

- The ideal Gazebo robot drives straight and misses by about 0.5 cm. The real robot misses by about 7 cm, mostly sideways. A speed ratio between the left and right sides of about 0.3 % would explain this.
- In the spin test, Gazebo also shifts the centre by about 8 cm (wheel slip of the skid-steer), close to the real robot.
- The match in travelled distance (`|y|`) is **not** evidence that the model is accurate: the run durations in the firmware were tuned by trial.
- **One improvement (D5):** adding a left/right speed ratio `ε = 0.285 %` (calibrated on runs 1, 3, 5) reduces the mean error on test runs 2 and 4 from 6.75 cm to 0.08 cm and the RMSE from 7.12 cm to 2.25 cm. With only two test runs, this is a rough estimate.

### Not measured (do not treat as results)

- Wheel speed vs PWM (`k`), dead band `d0`, and effective track width `b` were **not** measured on the robot. The model uses `b = 0.188 m` from the SDF.
- The final heading angle was not measured. The spin angle is assumed to be 360°, and the heading in the straight test is estimated from the sideways offset.
- A trim test was not done (trim is 0 in all runs).

## How to run

### 1. Notebook (Python only)

```bash
pip install -r requirements.txt
jupyter notebook A1_Tim_Kode.ipynb      # Restart & Run All
python tests_fixtures/test_modules.py   # quick test of all modules
```

### 2. Gazebo + ROS 2 (optional; Ubuntu 22.04, Gazebo Fortress, ROS 2 Humble)

```bash
cd sim
./run.sh lurus     --v 0.51993 --trials 5      # straight 3 m
./run.sh putar     --w 3.06497 --trials 5      # spin 360°
./run.sh lingkaran --v 0.52911 --trials 5      # circle Ø 80 cm
./run_b3.sh                                    # B3 warehouse navigation
HEADLESS=1 ./run.sh lurus --v 0.51993          # without the Gazebo window
python3 analisis_banding.py                    # real vs Gazebo tables and figures
```

Results are written to `sim/hasil/` and `sim/hasil_b3/`; the analysis writes the `banding_*.csv` and `perbaikan_d5.csv` files and the figures in `sim/`.

## Team

| Name | Role |
|---|---|
| Jefferson Darren Cendres | Lead |
| Jeremy Jahja | Member |
| Nicky Marcellino Kwan | Member |
| Winsen Olando | Member |
