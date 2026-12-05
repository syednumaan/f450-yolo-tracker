# F450 Autonomous YOLO Target Tracker

Closed-loop visual servoing and autonomous target tracking on a custom 1.30 kg F450 quadcopter using **ROS 2 Jazzy**, **Gazebo Harmonic**, **ArduPilot SITL**, **MAVROS**, and **Ultralytics YOLO26n**.

## Roadmap
- [x] **Phase 1 — Onboard Camera & ROS 2 Bridge:** Mount forward-facing RGB camera on F450 and stream via `ros_gz_bridge`.
- [ ] **Phase 2 — Moving Target World:** Add a moving target with a repeatable test trajectory in `worlds/f450_tracking.sdf`.
- [x] **Phase 3 — YOLO26n Perception Node:** Detect target in real time and compute pixel & area tracking errors.
- [x] **Phase 4 — Closed-Loop PID Controller & Failsafe:** Publish MAVROS velocity setpoints with lost-target hover protection.
- [x] **Phase 5 — Benchmarking & Metrics:** Record flights in `rosbag2` and plot P vs. PID tracking RMSE, latency, and settling time.

## Benchmarking & Results (P vs. PID)

Recorded 45-second tracking runs (`rosbag2_p_mode` and `rosbag2_pid_mode`) in Gazebo Harmonic with ArduPilot SITL + MAVROS and analyzed `/f450/target_error` via `benchmarks/analyze_benchmark.py`:

| Metric | P-Controller (Baseline) | PID Controller (Tuned) | Delta |
| :--- | :---: | :---: | :---: |
| Lateral Tracking RMSE (px) | 44.73 | 61.35 | -37.2% |
| Peak Lateral Error (px) | 288.0 | 307.0 | -6.6% |
| Standoff Area RMSE (px²) | 11581 | 12571 | — |
| Target Lock Rate (%) | 49.8% | 32.9% | — |

On this benchmark lap, the P-only baseline achieved lower lateral and standoff error and a higher lock rate than the PID configuration (`kp=0.0040, ki=0.0002, kd=0.0008` for yaw; `kp=0.00010, ki=0.00001, kd=0.00003` for forward speed), highlighting sensitivity to D-term noise/lag and target re-acquisition dynamics during sharp path turns.

![P vs PID Comparison](benchmarks/p_vs_pid_comparison.png)
