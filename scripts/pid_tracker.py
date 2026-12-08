#!/usr/bin/env python3
import argparse
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from mavros_msgs.msg import PositionTarget


def clamp(val, min_val, max_val):
    return max(min_val, min(max_val, val))


class MetricPidTrackerNode(Node):
    def __init__(self, mode='pid', standoff_m=3.0):
        super().__init__('pid_tracker_node')
        self.mode = mode.lower()
        self.standoff_m = standoff_m

        # Metric gains (m -> m/s for forward velocity, rad -> rad/s for yaw rate)
        if self.mode == 'p':
            self.kp_dist, self.ki_dist, self.kd_dist = 0.80, 0.0, 0.0
            self.kp_yaw, self.ki_yaw, self.kd_yaw = 1.20, 0.0, 0.0
        else:
            self.kp_dist, self.ki_dist, self.kd_dist = 0.85, 0.05, 0.15
            self.kp_yaw, self.ki_yaw, self.kd_yaw = 1.30, 0.05, 0.20

        # PID state
        self.int_dist = 0.0
        self.int_yaw = 0.0
        self.prev_err_dist = 0.0
        self.prev_err_yaw = 0.0
        self.filt_d_dist = 0.0
        self.filt_d_yaw = 0.0
        self.last_pid_time = None

        # 3-State Recovery FSM: TRACKING -> SEARCHING -> HOVER
        self.state = 'HOVER'
        self.last_seen_time = None
        self.last_yaw_dir = 1.0
        self.search_delay_s = 0.5
        self.hover_timeout_s = 12.0

        # Latest 3D body-frame detection (x=forward m, y=left m, z=up m; x=-1 if lost)
        self.target_x = -1.0
        self.target_y = 0.0
        self.target_z = 0.0

        self.sub = self.create_subscription(
            PointStamped, '/f450/target_3d', self.target_callback, 10
        )
        self.cmd_pub = self.create_publisher(
            PositionTarget, '/mavros/setpoint_raw/local', 10
        )

        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f'3D Metric Tracker started | mode={self.mode.upper()} | standoff={self.standoff_m:.2f} m'
        )

    def target_callback(self, msg):
        self.target_x = float(msg.point.x)
        self.target_y = float(msg.point.y)
        self.target_z = float(msg.point.z)

        if self.target_x > 0.0:
            self.last_seen_time = time.monotonic()
            self.last_yaw_dir = 1.0 if self.target_y >= 0.0 else -1.0

    def reset_pid(self):
        self.int_dist = 0.0
        self.int_yaw = 0.0
        self.prev_err_dist = 0.0
        self.prev_err_yaw = 0.0
        self.filt_d_dist = 0.0
        self.filt_d_yaw = 0.0
        self.last_pid_time = None

    def publish_velocity(self, vx, vy, vz, yaw_rate):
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

    def control_loop(self):
        now = time.monotonic()

        # Check target visibility & update FSM state
        if self.target_x > 0.0:
            if self.state != 'TRACKING':
                self.get_logger().info('FSM -> TRACKING (3D lock acquired)')
                self.reset_pid()
            self.state = 'TRACKING'
        elif self.last_seen_time is not None:
            lost_dt = now - self.last_seen_time
            if lost_dt <= self.search_delay_s:
                pass
            elif lost_dt <= self.hover_timeout_s:
                if self.state != 'SEARCHING':
                    self.get_logger().info('FSM -> SEARCHING (yaw sweep)')
                    self.reset_pid()
                self.state = 'SEARCHING'
            else:
                if self.state != 'HOVER':
                    self.get_logger().info('FSM -> HOVER (search timeout)')
                    self.reset_pid()
                self.state = 'HOVER'
        else:
            self.state = 'HOVER'

        # Compute commands per FSM state
        if self.state == 'TRACKING' and self.target_x > 0.0:
            err_dist = self.target_x - self.standoff_m
            err_yaw = math.atan2(self.target_y, self.target_x)

            if self.last_pid_time is None:
                dt = 0.05
            else:
                dt = max(1e-3, now - self.last_pid_time)
            self.last_pid_time = now

            # Integral with anti-windup clamp
            self.int_dist = clamp(self.int_dist + err_dist * dt, -2.0, 2.0)
            self.int_yaw = clamp(self.int_yaw + err_yaw * dt, -1.0, 1.0)

            # Low-pass filtered derivative (alpha = 0.3)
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
            self.publish_velocity(0.0, 0.0, 0.0, 0.45 * self.last_yaw_dir)

        else:
            self.publish_velocity(0.0, 0.0, 0.0, 0.0)


def main():
    parser = argparse.ArgumentParser(description='F450 3D Metric Target Tracker')
    parser.add_argument('--mode', choices=['p', 'pid'], default='pid')
    parser.add_argument('--standoff', type=float, default=3.0)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = MetricPidTrackerNode(mode=args.mode, standoff_m=args.standoff)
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
