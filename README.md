# F450 Autonomous YOLO Target Tracker

Closed-loop visual servoing and autonomous target tracking on a custom 1.30 kg F450 quadcopter using **ROS 2 Jazzy**, **Gazebo Harmonic**, **ArduPilot SITL**, **MAVROS**, and **Ultralytics YOLO26n**.

## Roadmap
- [ ] **Phase 1 — Onboard Camera & ROS 2 Bridge:** Mount forward-facing RGB camera on F450 and stream via `ros_gz_bridge`.
- [ ] **Phase 2 — Moving Target World:** Add a moving target with a repeatable test trajectory in `worlds/f450_tracking.sdf`.
- [ ] **Phase 3 — YOLO26n Perception Node:** Detect target in real time and compute pixel & area tracking errors.
- [ ] **Phase 4 — Closed-Loop PID Controller & Failsafe:** Publish MAVROS velocity setpoints with lost-target hover protection.
- [ ] **Phase 5 — Benchmarking & Metrics:** Record flights in `rosbag2` and plot P vs. PID tracking RMSE, latency, and settling time.
