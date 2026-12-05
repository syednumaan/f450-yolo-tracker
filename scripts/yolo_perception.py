#!/usr/bin/env python3
import time
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
from ultralytics import YOLO


class YoloPerceptionNode(Node):
    def __init__(self):
        super().__init__('yolo_perception_node')
        self.bridge = CvBridge()
        self.model = YOLO('yolo26n.pt')

        self.sub = self.create_subscription(
            Image, '/f450/camera/image', self.image_callback, 10
        )
        # x = error_x (px), y = error_y (px), z = bbox_area (px^2, -1.0 if lost)
        self.error_pub = self.create_publisher(Point, '/f450/target_error', 10)
        self.get_logger().info('YOLO26n perception node started. Waiting for frames...')

    def image_callback(self, msg):
        t_start = time.perf_counter()
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w, _ = frame.shape
        cx_img, cy_img = w // 2, h // 2

        # Run YOLO26n inference for class 0 (person)
        results = self.model.predict(frame, classes=[0], conf=0.4, verbose=False)[0]
        latency_ms = (time.perf_counter() - t_start) * 1000.0
        fps = 1000.0 / latency_ms if latency_ms > 0 else 0.0

        error_msg = Point(x=0.0, y=0.0, z=-1.0)

        # Draw center crosshair
        cv2.line(frame, (cx_img - 15, cy_img), (cx_img + 15, cy_img), (255, 255, 255), 1)
        cv2.line(frame, (cx_img, cy_img - 15), (cx_img, cy_img + 15), (255, 255, 255), 1)

        if len(results.boxes) > 0:
            # Pick highest-confidence person detection
            best_box = results.boxes[0]
            x1, y1, x2, y2 = map(int, best_box.xyxy[0])
            conf = float(best_box.conf[0])

            cx_box = (x1 + x2) // 2
            cy_box = (y1 + y2) // 2
            area = float((x2 - x1) * (y2 - y1))

            # Positive error_x = target is to the left (yaw left)
            error_x = float(cx_img - cx_box)
            error_y = float(cy_img - cy_box)
            error_msg = Point(x=error_x, y=error_y, z=area)

            # Draw bounding box, target center, and error vector
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(frame, (cx_box, cy_box), 5, (0, 0, 255), -1)
            cv2.line(frame, (cx_img, cy_img), (cx_box, cy_box), (0, 255, 255), 2)
            cv2.putText(
                frame, f'Person {conf:.2f} | err_x: {int(error_x)}px',
                (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
            )
        else:
            cv2.putText(
                frame, 'TARGET LOST', (20, 65),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2
            )

        self.error_pub.publish(error_msg)

        # HUD overlay
        cv2.putText(
            frame, f'YOLO26n | {fps:.1f} FPS ({latency_ms:.1f} ms)',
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
