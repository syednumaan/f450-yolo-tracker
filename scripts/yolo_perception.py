#!/usr/bin/env python3
import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
import message_filters
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Point, PointStamped
from cv_bridge import CvBridge
from ultralytics import YOLO


class YoloPerceptionNode(Node):
    def __init__(self):
        super().__init__('yolo_perception_node')
        self.bridge = CvBridge()
        self.model = YOLO('yolo26n.pt')

        # Pinhole intrinsics (updated dynamically from /f450/camera/camera_info)
        self.fx = 554.3827
        self.fy = 554.3827
        self.cx = 320.0
        self.cy = 240.0

        # Camera mount offset & downward pitch from models/f450/model.sdf
        self.cam_pitch = 0.26
        self.cos_pitch = math.cos(self.cam_pitch)
        self.sin_pitch = math.sin(self.cam_pitch)

        self.info_sub = self.create_subscription(
            CameraInfo, '/f450/camera/camera_info', self.info_callback, 10
        )

        # Synchronized RGB + Depth subscribers
        self.rgb_sub = message_filters.Subscriber(self, Image, '/f450/camera/image')
        self.depth_sub = message_filters.Subscriber(self, Image, '/f450/camera/depth_image')
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=10, slop=0.05
        )
        self.ts.registerCallback(self.rgbd_callback)

        # Legacy 2D error topic (kept until Phase 4 controller switch)
        self.error_pub = self.create_publisher(Point, '/f450/target_error', 10)
        # New 3D metric target position in body frame (x=forward m, y=left m, z=up m; x=-1 if lost)
        self.target_3d_pub = self.create_publisher(PointStamped, '/f450/target_3d', 10)

        self.get_logger().info('YOLO26n RGB-D 3D perception node started. Waiting for synchronized frames...')

    def info_callback(self, msg):
        if msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.fx = float(msg.k[0])
            self.fy = float(msg.k[4])
            self.cx = float(msg.k[2])
            self.cy = float(msg.k[5])

    def rgbd_callback(self, rgb_msg, depth_msg):
        t_start = time.perf_counter()
        frame = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        depth_img = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        if depth_img.ndim == 3:
            depth_img = depth_img[:, :, 0]

        h, w, _ = frame.shape
        cx_img, cy_img = w // 2, h // 2

        # Run YOLO26n inference for class 0 (person)
        results = self.model.predict(frame, classes=[0], conf=0.4, verbose=False)[0]
        latency_ms = (time.perf_counter() - t_start) * 1000.0
        fps = 1000.0 / latency_ms if latency_ms > 0 else 0.0

        error_msg = Point(x=0.0, y=0.0, z=-1.0)
        target_3d = PointStamped()
        target_3d.header.stamp = self.get_clock().now().to_msg()
        target_3d.header.frame_id = 'f450/base_link'
        target_3d.point = Point(x=-1.0, y=0.0, z=0.0)

        # Draw center crosshair
        cv2.line(frame, (cx_img - 15, cy_img), (cx_img + 15, cy_img), (255, 255, 255), 1)
        cv2.line(frame, (cx_img, cy_img - 15), (cx_img, cy_img + 15), (255, 255, 255), 1)

        if len(results.boxes) > 0:
            best_box = results.boxes[0]
            x1, y1, x2, y2 = map(int, best_box.xyxy[0])
            conf = float(best_box.conf[0])

            cx_box = (x1 + x2) // 2
            cy_box = (y1 + y2) // 2
            area = float((x2 - x1) * (y2 - y1))

            error_x = float(cx_img - cx_box)
            error_y = float(cy_img - cy_box)
            error_msg = Point(x=error_x, y=error_y, z=area)

            # Sample median depth from central 30% patch of bounding box
            pad_x = max(2, int(0.15 * (x2 - x1)))
            pad_y = max(2, int(0.15 * (y2 - y1)))
            px1 = max(0, cx_box - pad_x)
            px2 = min(w, cx_box + pad_x + 1)
            py1 = max(0, cy_box - pad_y)
            py2 = min(h, cy_box + pad_y + 1)

            patch = depth_img[py1:py2, px1:px2]
            valid = patch[np.isfinite(patch) & (patch > 0.2) & (patch < 15.0)]

            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.rectangle(frame, (px1, py1), (px2, py2), (255, 255, 0), 1)
            cv2.circle(frame, (cx_box, cy_box), 5, (0, 0, 255), -1)

            if valid.size > 0:
                z_opt = float(np.median(valid))
                x_opt = (cx_box - self.cx) * z_opt / self.fx
                y_opt = (cy_box - self.cy) * z_opt / self.fy

                # Optical frame -> un-pitched camera FLU -> body FLU (0.26 rad downward tilt)
                x_cam = z_opt
                y_cam = -x_opt
                z_cam = -y_opt

                x_body = x_cam * self.cos_pitch + z_cam * self.sin_pitch + 0.15
                y_body = y_cam
                z_body = -x_cam * self.sin_pitch + z_cam * self.cos_pitch - 0.02

                target_3d.point = Point(x=x_body, y=y_body, z=z_body)

                cv2.putText(
                    frame, f'Person {conf:.2f} | X:{x_body:.2f}m Y:{y_body:+.2f}m',
                    (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
                )
            else:
                cv2.putText(
                    frame, f'Person {conf:.2f} | Depth: N/A',
                    (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2
                )
        else:
            cv2.putText(
                frame, 'TARGET LOST', (20, 65),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2
            )

        self.error_pub.publish(error_msg)
        self.target_3d_pub.publish(target_3d)

        cv2.putText(
            frame, f'YOLO26n RGB-D | {fps:.1f} FPS ({latency_ms:.1f} ms)',
            (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2
        )
        cv2.imshow('F450 YOLO26n Perception', frame)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = YoloPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
