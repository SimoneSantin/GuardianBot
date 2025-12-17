#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2

#Person detection Node using YOLOV8 library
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

        self.stop_threshold = 10000  # area threshold, decrease to stop earlier
        self.model = YOLO('yolov8n.pt')

    def image_callback(self, msg: Image):
        # Convert ROS image to OpenCV format
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Run YOLO inference on the current frame
        results = self.model.predict(frame, verbose=False)[0]

        max_area = 0
        person_seen = False

        for r in results.boxes:
            # Consider only detections classified as person (class 0)
            cls_id = int(r.cls[0])
            if cls_id == 0:
                # Bounding box coordinates 
                x1, y1, x2, y2 = r.xyxy[0]

                w = float(x2 - x1)
                h = float(y2 - y1)
                area = w * h

                # Use the largest bounding box as a proxy for proximity
                if area > max_area:
                    max_area = area
                    person_seen = True

        distance_msg = Float32()

        if person_seen:
            # Stop the robot if the person is closer than the threshold
            if max_area > self.stop_threshold:
                distance_msg.data = 1.0
                self.get_logger().warn("Person too close! ALERT!")
                msg = Float32()
                msg.data = 2.0
                self.state_pub.publish(msg)
            else:
                distance_msg.data = float(max_area)
        else:
            # No person detected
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
