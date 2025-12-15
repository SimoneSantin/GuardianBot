#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from ultralytics import YOLO
import cv2

class PersonAlertNode(Node):
    def __init__(self):
        super().__init__('person_alert_node')
        self.get_logger().info("PersonAlertNode started")

        self.bridge = CvBridge()
        self.create_subscription(
            Image,
            '/oakd/rgb/preview/image_raw',
            self.image_callback,
            1
        )

        self.state_pub = self.create_publisher(
            Float32,
            "/patrol_state",
            10
        )

        self.dist_pub = self.create_publisher(Float32, '/person_distance', 10)

        self.stop_threshold = 40000  # area threshold
        self.model = YOLO('yolov8n.pt')

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        results = self.model.predict(frame, verbose=False)[0]

        max_area = 0
        person_seen = False

        for r in results.boxes:
            cls_id = int(r.cls[0])
            if cls_id == 0:  # person class
                x1, y1, x2, y2 = r.xyxy[0]

                x1 = float(x1)
                y1 = float(y1)
                x2 = float(x2)
                y2 = float(y2)

                w = x2 - x1
                h = y2 - y1
                area = w * h

                if area > max_area:
                    max_area = area
                    person_seen = True

        distance_msg = Float32()

        if person_seen:
            if max_area > self.stop_threshold:
                distance_msg.data = 1.0  # alert
                self.get_logger().warn("Person too close! ALERT!")
                msg = Float32()
                msg.data = 2.0
                self.state_pub.publish(msg)
            else:
                distance_msg.data = float(max_area)
        else:
            distance_msg.data = 0.0

        self.dist_pub.publish(distance_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PersonAlertNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
