#!/usr/bin/env python3
import argparse
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from mavros_msgs.msg import PositionTarget


class PID:
    def __init__(self, kp, ki, kd, limit):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None

    def update(self, error, now):
        if self.prev_time is None:
            dt = 0.05
        else:
            dt = max(now - self.prev_time, 1e-3)

        self.integral = max(min(self.integral + error * dt, 50.0), -50.0)
        derivative = (error - self.prev_error) / dt
        out = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

        self.prev_error = error
        self.prev_time = now
        return max(min(out, self.limit), -self.limit)


class F450PidTracker(Node):
    def __init__(self, mode='pid'):
        super().__init__('f450_pid_tracker')
        self.mode = mode

        # Yaw PID (pixel error -> rad/s) & Forward Speed PID (area error -> m/s)
        if mode == 'p':
            self.yaw_pid = PID(kp=0.0045, ki=0.0, kd=0.0, limit=0.8)
            self.fwd_pid = PID(kp=0.00012, ki=0.0, kd=0.0, limit=1.8)
        else:
            self.yaw_pid = PID(kp=0.0040, ki=0.0002, kd=0.0008, limit=0.8)
            self.fwd_pid = PID(kp=0.00010, ki=0.00001, kd=0.00003, limit=1.8)

        # Target bounding-box area (px^2) corresponding to ~4 m standoff
        self.target_area = 18000.0
        self.failsafe_timeout = 1.0

        self.last_error_x = 0.0
        self.last_area = -1.0
        self.last_seen_time = 0.0

        self.sub = self.create_subscription(
            Point, '/f450/target_error', self.error_cb, 10
        )
        self.cmd_pub = self.create_publisher(
            PositionTarget, '/mavros/setpoint_raw/local', 10
        )
        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(f'PID Tracker started in [{mode.upper()}] mode.')

    def error_cb(self, msg: Point):
        if msg.z > 0.0:
            self.last_error_x = msg.x
            self.last_area = msg.z
            self.last_seen_time = time.monotonic()

    def publish_velocity(self, vx: float, vy: float, vz: float, yaw_rate: float):
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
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
        if (now - self.last_seen_time) > self.failsafe_timeout or self.last_area <= 0.0:
            self.yaw_pid.reset()
            self.fwd_pid.reset()
            self.publish_velocity(0.0, 0.0, 0.0, 0.0)
            return

        yaw_rate = self.yaw_pid.update(self.last_error_x, now)
        area_error = self.target_area - self.last_area
        vx = self.fwd_pid.update(area_error, now)

        # Deadband to prevent micro-jitters when centered
        if abs(self.last_error_x) < 12.0:
            yaw_rate = 0.0
        if abs(area_error) < 1500.0:
            vx = 0.0

        self.publish_velocity(vx, 0.0, 0.0, yaw_rate)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['p', 'pid'], default='pid')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = F450PidTracker(mode=args.mode)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_velocity(0.0, 0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
