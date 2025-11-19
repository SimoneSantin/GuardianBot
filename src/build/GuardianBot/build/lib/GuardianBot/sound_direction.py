#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import numpy as np
import time

#MAYBE THIS CLASS IS USELESS AND REDUNDANT, IN CASE, INTEGRATE IT WITH MIC DETECTION

class SoundDirectionNode(Node):

    def __init__(self):
        super().__init__('sound_direction_node')
        self.get_logger().info("SoundDirectionNode started")

        # Topic input from your ReSpeaker node
        self.sub = self.create_subscription(
            Float32,
            '/sound_angle_raw',      # YOU PUBLISH THIS FROM YOUR MIC SCRIPT
            self.sound_callback,
            10
        )

        # Topic output for navigation
        self.pub = self.create_publisher(
            Float32,
            '/sound_direction',
            10
        )

        # Filtering parameters
        self.last_valid_angle = None
        self.last_detect_time = 0.0
        self.min_interval = 0.3      # seconds
        self.min_intensity = 0.25    # TODO: integrate real intensity

    def sound_callback(self, msg):
        angle = msg.data

        now = time.time()
        if now - self.last_detect_time < self.min_interval:
            return

        # OPTIONAL: Here you'd check audio energy
        intensity = 1.0  # placeholder

        if intensity < self.min_intensity:
            return

        self.last_valid_angle = angle
        self.last_detect_time = now

        out = Float32()
        out.data = angle
        self.pub.publish(out)

        self.get_logger().info(f"Publishing sound direction {angle:.1f}°")


def main(args=None):
    rclpy.init(args=args)
    node = SoundDirectionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
