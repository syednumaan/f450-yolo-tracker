#!/usr/bin/env python3
import argparse
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import Float32
from mavros_msgs.msg import PositionTarget


def clamp(val, min_val, max_val):
    return max(min_val, min(max_val, val))


class YawCompensatedKalman2D:
    """Constant-velocity Kalman filter in body frame with ego-yaw compensation."""

    def __init__(self, process_noise_acc=1.2, meas_noise_std=0.08):
        self.q_acc = process_noise_acc
        self.R = np.eye(2) * (meas_noise_std ** 2)
        self.H = np.array([[1.0, 0.0, 0.0, 0.0],
                           [0.0, 1.0, 0.0, 0.0]])
        self.x = np.zeros(4)
        self.P = np.eye(4)
        self.initialized = False
        self.outlier_streak = 0

    def reset(self):
        self.x = np.zeros(4)
        self.P = np.eye(4)
        self.initialized = False
        self.outlier_streak = 0

    def init_state(self, mx, my):
        self.x = np.array([mx, my, 0.0, 0.0], dtype=float)
        self.P = np.diag([0.05, 0.05, 0.5, 0.5])
        self.initialized = True
        self.outlier_streak = 0

    def predict(self, dt, yaw_rate=0.0):
        if not self.initialized or dt <= 0.0:
            return

        # Constant-velocity transition + rotation by -yaw_rate * dt into new body frame
        dpsi = yaw_rate * dt
        c = math.cos(dpsi)
        s = math.sin(dpsi)

        F = np.array([
            [c,  s, c * dt,  s * dt],
            [-s, c, -s * dt, c * dt],
            [0.0, 0.0, c,  s],
            [0.0, 0.0, -s, c]
        ])

        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        q = self.q_acc ** 2
        Q = q * np.array([
            [0.25 * dt4, 0.0,        0.5 * dt3, 0.0],
            [0.0,        0.25 * dt4, 0.0,       0.5 * dt3],
            [0.5 * dt3,  0.0,        dt2,       0.0],
            [0.0,        0.5 * dt3,  0.0,       dt2]
        ])

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, mx, my):
        if not self.initialized:
            self.init_state(mx, my)
            return True

        z = np.array([mx, my], dtype=float)
        y_res = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        nis = float(y_res.T @ np.linalg.inv(S) @ y_res)

        # Gate single-frame depth spikes (chi-square threshold for 2 DoF)
        if nis > 16.0 and self.outlier_streak < 3:
            self.outlier_streak += 1
            return False

        self.outlier_streak = 0
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + (K @ y_res)
        I = np.eye(4)
        self.P = (I - K @ self.H) @ self.P
        return True


class MetricPidTrackerNode(Node):
    def __init__(self, mode='kf_pid', standoff_m=3.0, occlusion_start=15.0, occlusion_dur=0.0):
        super().__init__('pid_tracker_node')
        self.mode = mode.lower()
        self.standoff_m = standoff_m
        self.use_kf = (self.mode == 'kf_pid')
        self.occlusion_start = occlusion_start
        self.occlusion_dur = occlusion_dur
        self.node_start_time = time.monotonic()

        # Metric gains (m -> m/s for forward velocity, rad -> rad/s for yaw rate)
        if self.mode == 'p':
            self.kp_dist, self.ki_dist, self.kd_dist = 0.80, 0.0, 0.0
            self.kp_yaw, self.ki_yaw, self.kd_yaw = 1.20, 0.0, 0.0
        elif self.mode == 'pid':
            self.kp_dist, self.ki_dist, self.kd_dist = 0.85, 0.05, 0.15
            self.kp_yaw, self.ki_yaw, self.kd_yaw = 1.30, 0.05, 0.20
        else:
            # Kalman-filtered PID + velocity feedforward
            self.kp_dist, self.ki_dist, self.kd_dist = 0.90, 0.04, 0.12
            self.kp_yaw, self.ki_yaw, self.kd_yaw = 1.35, 0.04, 0.16

        self.kf = YawCompensatedKalman2D(process_noise_acc=1.2, meas_noise_std=0.08)

        # PID state
        self.int_dist = 0.0
        self.int_yaw = 0.0
        self.prev_err_dist = 0.0
        self.prev_err_yaw = 0.0
        self.filt_d_dist = 0.0
        self.filt_d_yaw = 0.0
        self.last_pid_time = None
        self.last_loop_time = None
        self.last_cmd_yaw_rate = 0.0

        # 3-State Recovery FSM: TRACKING (incl. KF occlusion coasting) -> SEARCHING -> HOVER
        self.state = 'HOVER'
        self.last_seen_time = None
        self.last_yaw_dir = 1.0
        self.coast_timeout_s = 1.2 if self.use_kf else 0.5
        self.hover_timeout_s = 12.0

        # Latest raw 3D body-frame detection (x=forward m, y=left m, z=up m; x=-1 if lost)
        self.raw_x = -1.0
        self.raw_y = 0.0
        self.raw_z = 0.0
        self.has_new_meas = False

        self.sub = self.create_subscription(
            PointStamped, '/f450/target_3d', self.target_callback, 10
        )
        self.cmd_pub = self.create_publisher(
            PositionTarget, '/mavros/setpoint_raw/local', 10
        )
        self.pred_pub = self.create_publisher(
            PointStamped, '/f450/target_predicted', 10
        )
        self.latency_pub = self.create_publisher(
            Float32, '/f450/control_latency_ms', 10
        )

        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f'3D Metric Tracker started | mode={self.mode.upper()} | KF={self.use_kf} | standoff={self.standoff_m:.2f} m'
        )

    def target_callback(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns > 0:
            now_ns = self.get_clock().now().nanoseconds
            latency_ms = max(0.0, (now_ns - stamp_ns) / 1e6)
            self.latency_pub.publish(Float32(data=float(latency_ms)))

        # Optional synthetic occlusion window for repeatable benchmark trials
        elapsed = time.monotonic() - self.node_start_time
        if self.occlusion_dur > 0.0 and self.occlusion_start <= elapsed <= (self.occlusion_start + self.occlusion_dur):
            self.raw_x = -1.0
            self.raw_y = 0.0
            self.raw_z = 0.0
            self.has_new_meas = False
            return

        self.raw_x = float(msg.point.x)
        self.raw_y = float(msg.point.y)
        self.raw_z = float(msg.point.z)
        self.has_new_meas = True

        if self.raw_x > 0.0:
            self.last_seen_time = time.monotonic()
            self.last_yaw_dir = 1.0 if self.raw_y >= 0.0 else -1.0

    def reset_pid(self):
        self.int_dist = 0.0
        self.int_yaw = 0.0
        self.prev_err_dist = 0.0
        self.prev_err_yaw = 0.0
        self.filt_d_dist = 0.0
        self.filt_d_yaw = 0.0
        self.last_pid_time = None

    def publish_velocity(self, vx, vy, vz, yaw_rate):
        self.last_cmd_yaw_rate = float(yaw_rate)
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.coordinate_frame = PositionTarget.FRAME_BODY_NED
        msg.type_mask = (
            PositionTarget.IGNORE_PX
            | PositionTarget.IGNORE_PY
            | PositionTarget.IGNORE_PZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW
        )
        msg.velocity.x = float(vx)
        msg.velocity.y = float(vy)
        msg.velocity.z = float(vz)
        msg.yaw_rate = float(yaw_rate)
        self.cmd_pub.publish(msg)

    def publish_predicted(self, px, py, pz):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'f450/base_link'
        msg.point = Point(x=float(px), y=float(py), z=float(pz))
        self.pred_pub.publish(msg)

    def control_loop(self):
        now = time.monotonic()
        loop_dt = 0.05 if self.last_loop_time is None else clamp(now - self.last_loop_time, 1e-3, 0.25)
        self.last_loop_time = now

        if self.use_kf and self.kf.initialized:
            self.kf.predict(loop_dt, self.last_cmd_yaw_rate)

        visible = self.raw_x > 0.0
        if visible and self.has_new_meas and self.use_kf:
            self.kf.update(self.raw_x, self.raw_y)
        self.has_new_meas = False

        # FSM state transitions
        if visible:
            if self.state != 'TRACKING':
                self.get_logger().info('FSM -> TRACKING (3D lock acquired)')
                self.reset_pid()
            self.state = 'TRACKING'
        elif self.last_seen_time is not None:
            lost_dt = now - self.last_seen_time
            if lost_dt <= self.coast_timeout_s:
                if self.use_kf and self.kf.initialized and self.state == 'TRACKING':
                    pass  # Coast smoothly on Kalman prediction
            elif lost_dt <= self.hover_timeout_s:
                if self.state != 'SEARCHING':
                    if self.use_kf and self.kf.initialized:
                        y_proj = self.kf.x[1] + 0.5 * self.kf.x[3]
                        self.last_yaw_dir = 1.0 if y_proj >= 0.0 else -1.0
                    self.get_logger().info(
                        f'FSM -> SEARCHING (yaw sweep {"left" if self.last_yaw_dir > 0 else "right"})'
                    )
                    self.reset_pid()
                self.state = 'SEARCHING'
            else:
                if self.state != 'HOVER':
                    self.get_logger().info('FSM -> HOVER (search timeout)')
                    self.reset_pid()
                    self.kf.reset()
                self.state = 'HOVER'
        else:
            self.state = 'HOVER'

        # Compute control commands
        if self.state == 'TRACKING':
            if self.use_kf and self.kf.initialized:
                est_x = float(self.kf.x[0])
                est_y = float(self.kf.x[1])
                ff_vx = clamp(0.35 * float(self.kf.x[2]), -0.6, 0.8)
            elif visible:
                est_x = self.raw_x
                est_y = self.raw_y
                ff_vx = 0.0
            else:
                self.publish_predicted(-1.0, 0.0, 0.0)
                self.publish_velocity(0.0, 0.0, 0.0, 0.0)
                return

            self.publish_predicted(est_x, est_y, self.raw_z)

            err_dist = est_x - self.standoff_m
            err_yaw = math.atan2(est_y, max(0.3, est_x))

            dt = 0.05 if self.last_pid_time is None else max(1e-3, now - self.last_pid_time)
            self.last_pid_time = now

            self.int_dist = clamp(self.int_dist + err_dist * dt, -2.0, 2.0)
            self.int_yaw = clamp(self.int_yaw + err_yaw * dt, -1.0, 1.0)

            raw_d_dist = (err_dist - self.prev_err_dist) / dt
            raw_d_yaw = (err_yaw - self.prev_err_yaw) / dt
            self.filt_d_dist = 0.3 * raw_d_dist + 0.7 * self.filt_d_dist
            self.filt_d_yaw = 0.3 * raw_d_yaw + 0.7 * self.filt_d_yaw

            self.prev_err_dist = err_dist
            self.prev_err_yaw = err_yaw

            vx = (
                self.kp_dist * err_dist
                + self.ki_dist * self.int_dist
                + self.kd_dist * self.filt_d_dist
                + ff_vx
            )
            yaw_rate = (
                self.kp_yaw * err_yaw
                + self.ki_yaw * self.int_yaw
                + self.kd_yaw * self.filt_d_yaw
            )

            vx = clamp(vx, -1.5, 2.0)
            yaw_rate = clamp(yaw_rate, -1.0, 1.0)
            self.publish_velocity(vx, 0.0, 0.0, yaw_rate)

        elif self.state == 'SEARCHING':
            self.publish_predicted(-1.0, 0.0, 0.0)
            self.publish_velocity(0.0, 0.0, 0.0, 0.45 * self.last_yaw_dir)

        else:
            self.publish_predicted(-1.0, 0.0, 0.0)
            self.publish_velocity(0.0, 0.0, 0.0, 0.0)


def main():
    parser = argparse.ArgumentParser(description='F450 3D Metric & Predictive Target Tracker')
    parser.add_argument('--mode', choices=['p', 'pid', 'kf_pid'], default='kf_pid')
    parser.add_argument('--standoff', type=float, default=3.0)
    parser.add_argument('--occlusion-start', type=float, default=15.0)
    parser.add_argument('--occlusion-dur', type=float, default=0.0)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = MetricPidTrackerNode(
        mode=args.mode,
        standoff_m=args.standoff,
        occlusion_start=args.occlusion_start,
        occlusion_dur=args.occlusion_dur,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
