#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

import numpy as np
import time


class SoundFollower(Node):

    def __init__(self):
        super().__init__('sound_follower')

        # SUBSCRIBE to sound direction
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)

        # SUBSCRIBE to LIDAR scan
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)

        # PUBLISH movement commands
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # Internal state
        self.sound_angle = 0.0
        self.last_sound_time = 0.0

        # PARAMETERS -----------------------------
        self.sound_timeout = 2.0
        self.safe_distance = 0.35
        self.front_threshold = 0.25
        self.forward_speed = 0.22
        self.turn_k = 0.5
        self.avoid_turn_speed = 0.8
        self.avoid_backup_speed = -0.15
        # ----------------------------------------

        self.get_logger().info("SoundFollower navigation node started.")

    # -------------------------------------------------------
    # SOUND CALLBACK
    # -------------------------------------------------------
    def sound_cb(self, msg: Float32):
        self.sound_angle = msg.data
        self.last_sound_time = time.time()

        self.get_logger().info(f"[SOUND] angle = {self.sound_angle:.1f}°")

    # -------------------------------------------------------
    # LIDAR CALLBACK
    # -------------------------------------------------------
    def lidar_cb(self, msg: LaserScan):

        # Convert to numpy and remove inf/nan
        ranges = np.nan_to_num(
            np.array(msg.ranges),
            nan=10.0, posinf=10.0, neginf=10.0
        )

        n = len(ranges)

        # protect slicing for small LIDAR ranges
        mid = n // 2

        # 20-ray front sector
        front = np.min(ranges[max(0, mid - 10) : min(n, mid + 10)])

        # Left sector (40→80 rays to left of front)
        left = np.min(ranges[max(0, mid + 40) : min(n, mid + 80)])

        # Right sector (40→80 rays to right of front)
        right = np.min(ranges[max(0, mid - 80) : max(0, mid - 40)])

        twist = Twist()

        # -------------------------------------------------------
        # 1. OBSTACLE AVOIDANCE
        # -------------------------------------------------------

        if front < self.front_threshold:
            self.get_logger().warn(f"[AVOID] FRONT obstacle ({front:.2f} m) → backing up")
            twist.linear.x = self.avoid_backup_speed
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        if left < self.safe_distance:
            self.get_logger().warn(f"[AVOID] LEFT obstacle ({left:.2f} m) → turning RIGHT")
            twist.linear.x = 0.0
            twist.angular.z = -self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        if right < self.safe_distance:
            self.get_logger().warn(f"[AVOID] RIGHT obstacle ({right:.2f} m) → turning LEFT")
            twist.linear.x = 0.0
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        # -------------------------------------------------------
        # 2. FOLLOW SOUND (if recent)
        # -------------------------------------------------------
        if time.time() - self.last_sound_time < self.sound_timeout:

            angle_rad = np.deg2rad(self.sound_angle)

            twist.linear.x = self.forward_speed
            twist.angular.z = angle_rad * self.turn_k

            self.get_logger().info(
                f"[FOLLOW] sound={self.sound_angle:.1f}° | turn={twist.angular.z:.3f}"
            )

        else:
            # -------------------------------------------------------
            # 3. SEARCH MODE
            # -------------------------------------------------------
            twist.linear.x = 0.0
            twist.angular.z = 0.25
            self.get_logger().info("[SEARCH] No recent sound → rotating slowly")

        # Publish movement
        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = SoundFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
