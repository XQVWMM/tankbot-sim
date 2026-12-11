# TankBot Localization

Modeling, simulation, and EKF localization of **TankBot**, a tracked (skid-steer) differential-drive delivery robot built from an ESP32, an L298N motor driver, and two DC motors. Everything is pure Python (NumPy / SciPy / Matplotlib / Pandas): **no ROS 2, no Gazebo**.

The project follows the robot design cycle **model → simulate → build → validate**. Parts A–C cover modeling and simulation; Part D calibrates the model with measurements from the real robot and quantifies the *sim-to-real gap*.


---

## What is in this repository

| Part | Topic | What is implemented |
|---|---|---|
| **A1** | System architecture | Five-layer diagram (sensing, perception, planning, control, actuation) with concrete sensors, algorithms, and actuators |
| **A2** | Frames and poses | Homogeneous transforms for {world}, {robot}, {lidar}; inverse and composition checks (`T·T⁻¹ = I`) |
| **A3** | 3D orientation | Rotation matrix ↔ roll-pitch-yaw ↔ axis-angle ↔ unit quaternion; gimbal-lock demo |
| **A4** | Trajectory | Multi-segment quintic (rest-to-rest) profile, compared with a trapezoidal profile |
| **B1** | Kinematics | Differential-drive model, nonholonomic constraint check, track-slip factor `χ` (`b_eff = χ·b`) |
| **B2** | Motion control | Go-to-point, go-to-pose (polar coordinates), and waypoint-following controllers |
| **B3** | Path planning | 40×40 warehouse grid; A\*, Dijkstra, greedy best-first; replanning around an unmapped obstacle |
| **B4** | Noisy odometry | Monte Carlo (100 runs) on square and circle routes with scale-error and random wheel-distance noise |
| **B5** | Localization | EKF with range-bearing landmarks; consistency checks (NEES, 2σ coverage) |
| **B6** | Mapping | Written discussion of EKF-SLAM / pose-graph SLAM (no implementation required) |
| **C1** | Risk analysis | Simulation experiments for track slip, sensor quantization, and lidar noise |
| **D** | Real-robot validation | Calibration (`k`, dead band `d0`, effective track width `b`), 95 % confidence intervals, consistency test, sim-to-real analysis |

## Selected results (simulation, fixed seeds)

| Experiment | Result |
|---|---|
| Quintic trajectory (4 waypoints) | Peak speed 0.30 m/s, continuous acceleration, 32.2 s total |
| Motion control (3 scenarios) | Final position error below 2 cm in all cases |
| A\* vs Dijkstra (same optimal path, 9.18 m) | A\* expands **541** cells vs **960** for Dijkstra |
| Greedy best-first | 58 cells expanded, but 9.36 m (not optimal) |
| Unmapped obstacle | Detected, 2 replans, goal reached (9.88 m travelled) |
| Odometry drift (100 runs) | Final error 42.7 ± 25.9 cm (square), 23.7 ± 14.4 cm (circle) |
| EKF vs odometry only (50 runs) | Final RMSE 39.1 → **1.0 cm** (square), 30.7 → **1.1 cm** (circle) |
| EKF consistency | Mean NEES ≈ 3.2 / 3.1 (3 states), ±2σ coverage ≈ 92–97 % |


## Team

| Name |
| Jefferson Darren Cendres (lead) |
| Jeremy Jahja |
| Nicky Marcellino Kwan |
| Winsen Olando |
