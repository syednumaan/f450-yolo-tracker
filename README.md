

https://github.com/user-attachments/assets/8f7fa297-6118-4f0c-88cb-2877e752d3aa




# F450 Autonomous Target Tracker (YOLO26n + ROS 2 Jazzy + Gazebo Harmonic + ArduPilot SITL)

Autonomous vision-based person-tracking quadcopter pipeline built on **Ubuntu 24.04**, **ROS 2 Jazzy**, **Gazebo Harmonic**, **ArduPilot SITL**, **MAVROS**, and **Ultralytics YOLO26n**.

## System Architecture

1. **Simulation & Target World (`worlds/f450_tracking.sdf`, `models/`)**: Gazebo Harmonic simulation featuring the F450 quadcopter with a forward-facing RGB camera and a walking target moving along a loop path.
2. **Sensor & MAVLink Bridge (`scripts/start_stack.sh`, `ros_gz_bridge`, `mavros`)**: Bridges Gazebo camera frames (`/f450/camera/image`) into ROS 2 Jazzy and connects ArduPilot SITL (`UDP 14551`) with MAVROS (`/mavros/setpoint_raw/local`).
3. **Perception (`scripts/yolo_perception.py`)**: Runs Ultralytics `YOLO26n` (~30–40 FPS on CPU), computes horizontal pixel error and bounding-box area against a target standoff area (`18,000 px²`), and publishes `/f450/target_error`.
4. **Closed-Loop Controller & Search FSM (`scripts/pid_tracker.py`)**: Generates `PositionTarget.FRAME_BODY_NED` velocity and yaw-rate commands (`--mode p` or `--mode pid`) with a 3-state recovery finite state machine (`TRACKING` → `SEARCHING` yaw sweep at `0.45 rad/s` in the last-seen direction after `0.5 s` lost → `HOVER` failsafe after `12.0 s`).
5. **Benchmarking (`benchmarks/analyze_benchmark.py`)**: Parses `rosbag2` recordings (`rosbag2_p_mode` vs. `rosbag2_pid_mode`) to compute lateral RMSE, peak lateral error, standoff area RMSE, target lock rate, and comparison plots.

## Benchmarking & Results (P vs. PID)

Recorded 45-second tracking runs (`rosbag2_p_mode` and `rosbag2_pid_mode`) in Gazebo Harmonic with ArduPilot SITL + MAVROS and analyzed `/f450/target_error` via `benchmarks/analyze_benchmark.py`:

| Metric | P-Controller (Baseline) | PID Controller (Tuned) | Delta |
| :--- | :---: | :---: | :---: |
| Lateral Tracking RMSE (px) | 44.73 | 61.35 | -37.2% |
| Peak Lateral Error (px) | 288.0 | 307.0 | -6.6% |
| Standoff Area RMSE (px²) | 11581 | 12571 | — |
| Target Lock Rate (%) | 49.8% | 32.9% | — |

On this benchmark lap, the P-only baseline (`kp=0.0045` yaw, `kp=0.00012` forward) achieved lower lateral/standoff error and higher target lock rate than the PID configuration (`kp=0.0040, ki=0.0002, kd=0.0008` yaw; `kp=0.00010, ki=0.00001, kd=0.00003` forward), highlighting sensitivity to derivative/integral phase lag and target re-acquisition dynamics during cornering.

![P vs PID Comparison](benchmarks/p_vs_pid_comparison.png)

## Mistakes Encountered & Fixes

* **NumPy 2.x vs. ROS 2 Jazzy `cv_bridge` Crash:** Installing packages in `~/venv-yolo` pulled NumPy 2.x and newer OpenCV wheels, causing `cv_bridge` compatibility issues. Pinned compatible versions (`pip install "numpy<2" "opencv-python<4.12"`) to restore 30–40 FPS perception.
* **Drone Failing to Lift Off or Auto-Disarming:** Starting `pid_tracker.py` before takeoff caused its 20 Hz zero-velocity setpoints to override `takeoff 4` in `GUIDED` mode, and lingering background processes occasionally held simulation state. Fixed by taking off to `4 m` before launching `pid_tracker.py` and clearing stale processes with `pkill -9 -f pid_tracker.py` (`gz sim` / `arducopter` when resetting).
* **Hard Hover Stop on Target Loss:** Immediately zeroing velocities when the target left the camera frame caused the drone to freeze instead of searching. Replaced with a 3-state recovery FSM (`TRACKING` → `SEARCHING` → `HOVER`).
* **Terminal Sprawl & Bag Path/Name Collisions:** Running nodes separately across terminals was error-prone, running `ros2 bag record` from `~` placed bags outside `benchmarks/`, and re-recording failed when a bag folder already existed. Consolidated the stack into `scripts/start_stack.sh`, passed `--out=127.0.0.1:14551` to SITL, and removed existing bag folders before re-recording.

## Commands Used

```bash
# 1. Fix ~/venv-yolo NumPy / OpenCV compatibility & run perception
source ~/venv-yolo/bin/activate
pip install "numpy<2" "opencv-python<4.12"
source /opt/ros/jazzy/setup.bash
python3 ~/f450-yolo-tracker/scripts/yolo_perception.py

# 2. Run stack launcher & ArduPilot SITL
~/f450-yolo-tracker/scripts/start_stack.sh

source ~/venv-ardupilot/bin/activate
~/ardupilot/Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
  --out=127.0.0.1:14551 \
  --add-param-file=$HOME/f450-yolo-tracker/params/f450_sitl.param --map --console

# 3. Take off in MAVProxy (after EKF3 IMU0 is using GPS), then start tracker
# mode guided
# arm throttle
# takeoff 4
source /opt/ros/jazzy/setup.bash
python3 ~/f450-yolo-tracker/scripts/pid_tracker.py --mode pid

# 4. Clear old bags, record 45s P and PID runs, and run analysis
cd ~/f450-yolo-tracker/benchmarks
rm -rf ~/rosbag2_p_mode ~/rosbag2_pid_mode rosbag2_p_mode rosbag2_pid_mode p_vs_pid_comparison.png
pkill -f pid_tracker.py || true

source /opt/ros/jazzy/setup.bash
python3 ~/f450-yolo-tracker/scripts/pid_tracker.py --mode p &
timeout -s INT 45 ros2 bag record -o rosbag2_p_mode --topics /f450/target_error /mavros/setpoint_raw/local

pkill -f pid_tracker.py || true
python3 ~/f450-yolo-tracker/scripts/pid_tracker.py --mode pid &
timeout -s INT 45 ros2 bag record -o rosbag2_pid_mode --topics /f450/target_error /mavros/setpoint_raw/local

pkill -f pid_tracker.py || true
source /opt/ros/jazzy/setup.bash
source ~/venv-yolo/bin/activate
python3 ~/f450-yolo-tracker/benchmarks/analyze_benchmark.py

# 5. Commit & push to GitHub
cd ~/f450-yolo-tracker
git status
git add README.md scripts/ benchmarks/analyze_benchmark.py benchmarks/p_vs_pid_comparison.png
git commit -m "Document F450 YOLO26n tracker architecture, commands, mistakes, and P vs PID benchmark"
git push



## 3D RGB-D Metric Perception & Standoff Control

To eliminate target-pose sensitivity, quadcopter pitch coupling, and non-linear $1/Z^2$ scaling from 2D bounding-box area heuristics, the perception and control stack uses an **RGB-D sensor pipeline** that outputs metric 3D target coordinates in the drone's body frame (`f450/base_link`).

### Perception Pipeline
1. **Gazebo Harmonic RGB-D Sensor (`models/f450/model.sdf`):**
   - Upgraded `front_camera` to `type="rgbd_camera"` (`640×480` at `30 Hz`, `0.2 m – 15.0 m` depth range, `0.26 rad` downward mount pitch).
   - Publishes pixel-aligned RGB frames, metric depth maps (`32FC1`), and camera intrinsics under `/f450/camera/*`.
2. **ROS 2 Jazzy Topic Bridge (`scripts/start_stack.sh`):**
   - Bridges `/f450/camera/image`, `/f450/camera/depth_image`, and `/f450/camera/camera_info` into ROS 2 via `ros_gz_bridge`.
3. **Synchronized 3D Back-Projection (`scripts/yolo_perception.py`):**
   - Pairs RGB and depth frames using `message_filters.ApproximateTimeSynchronizer` (`50 ms` slop).
   - Runs **YOLO26n** (`classes=[0]`, `conf=0.4`) on the RGB stream and samples the **median depth** within a central `30%` inner patch of the bounding box (filtering out `NaN` and out-of-range pixels to reject background bleed).
   - Back-projects the bounding-box center $(u, v)$ and median depth $Z_{\text{opt}}$ into 3D optical coordinates using live `CameraInfo` intrinsics ($f_x, f_y, c_x, c_y$):
     $$X_{\text{opt}} = \frac{(u - c_x) Z_{\text{opt}}}{f_x}, \quad Y_{\text{opt}} = \frac{(v - c_y) Z_{\text{opt}}}{f_y}$$
   - Rotates by the `0.26 rad` downward camera tilt into `f450/base_link` Forward-Left-Up (FLU) coordinates and publishes `geometry_msgs/msg/PointStamped` on `/f450/target_3d`.
4. **3D Metric Standoff & Bearing Controller (`scripts/pid_tracker.py`):**
   - Subscribes to `/f450/target_3d` and regulates forward velocity against a true metric standoff (`3.0 m`) and yaw rate against horizontal bearing:
     $$e_{\text{dist}} = X_{\text{body}} - 3.0\text{ m}, \quad e_{\text{yaw}} = \text{atan2}(Y_{\text{body}}, X_{\text{body}})$$
   - Includes integral anti-windup clamping and a first-order low-pass filter on the derivative term.

### Key ROS 2 Perception & Control Topics

| Topic | Message Type | Description |
| :--- | :--- | :--- |
| `/f450/camera/image` | `sensor_msgs/msg/Image` | `640×480` RGB stream from Gazebo `rgbd_camera` |
| `/f450/camera/depth_image` | `sensor_msgs/msg/Image` | Pixel-aligned `32FC1` depth map in meters |
| `/f450/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Pinhole calibration matrix ($f_x, f_y, c_x, c_y$) |
| `/f450/target_3d` | `geometry_msgs/msg/PointStamped` | Target `(X, Y, Z)` position in `f450/base_link` meters (`X = -1.0` when lost) |
| `/mavros/setpoint_raw/local` | `mavros_msgs/msg/PositionTarget` | Body-frame velocity (`vx`) and `yaw_rate` commands (`20 Hz`) |

### Running the 3D Metric Tracker

```bash
# Terminal 1: ArduPilot SITL
source ~/venv-ardupilot/bin/activate
~/ardupilot/Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --out=127.0.0.1:14551 --add-param-file=$HOME/f450-yolo-tracker/params/f450_sitl.param --map --console

# Terminal 2: Gazebo Harmonic + ROS 2 RGB-D Bridge + MAVROS + YOLO26n 3D Perception
~/f450-yolo-tracker/scripts/start_stack.sh

# Terminal 3: 3D Metric PID Tracker (after takeoff to 4 m in GUIDED mode)
source /opt/ros/jazzy/setup.bash
python3 ~/f450-yolo-tracker/scripts/pid_tracker.py --mode pid --standoff 3.0
