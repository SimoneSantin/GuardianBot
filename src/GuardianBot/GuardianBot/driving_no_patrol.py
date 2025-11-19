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

        # SUBSCRIBE to sound direction (from microphone system)
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)

        # SUBSCRIBE to LIDAR scan
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)

        # PUBLISH to cmd_vel
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # Internal state
        self.sound_angle = 0.0       # degrees
        self.last_sound_time = 0.0

        # Parameters -------------------------
        self.sound_timeout = 2.0     # stop following if no sound updates
        self.safe_distance = 0.50    # meters
        self.forward_speed = 0.22    # robot forward speed
        self.turn_k = 0.015          # steering gain (smooth turning!)
        self.avoid_turn_speed = 0.8  # turning speed during avoidance
        self.avoid_backup_speed = -0.15
        self.avoid_front_threshold = 0.40
        # ------------------------------------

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

        ranges = np.array(msg.ranges)
        n = len(ranges)

        front = ranges[n//2]
        left  = ranges[n//4]
        right = ranges[-n//4]

        twist = Twist()

        # -------------------------------------------------------
        # 1. OBSTACLE AVOIDANCE (highest priority)
        # -------------------------------------------------------
        if front < self.avoid_front_threshold:
            self.get_logger().warn("[AVOID] FRONT obstacle → backing up")
            twist.linear.x = self.avoid_backup_speed
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        if left < self.safe_distance:
            self.get_logger().warn("[AVOID] LEFT obstacle → turning RIGHT")
            twist.linear.x = 0.0
            twist.angular.z = -self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        if right < self.safe_distance:
            self.get_logger().warn("[AVOID] RIGHT obstacle → turning LEFT")
            twist.linear.x = 0.0
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return


        # -------------------------------------------------------
        # 2. FOLLOW SOUND direction (soft turning)
        # -------------------------------------------------------
        time_since_sound = time.time() - self.last_sound_time

        if time_since_sound < self.sound_timeout:

            # Convert degrees to radians
            angle_rad = np.deg2rad(self.sound_angle)

            # Smooth proportional steering
            twist.linear.x = self.forward_speed
            twist.angular.z = angle_rad * self.turn_k

            self.get_logger().info(
                f"[FOLLOW] sound={self.sound_angle:.1f}°  " +
                f"turn={twist.angular.z:.3f}"
            )

        else:
            # -------------------------------------------------------
            # 3. IF NO SOUND → stop and rotate slowly (search mode)
            # -------------------------------------------------------
            twist.linear.x = 0.0
            twist.angular.z = 0.25  # slowly rotate to find sound
            self.get_logger().info("[SEARCH] No sound detected → rotating slowly")

        # Publish command
        self.cmd_pub.publish(twist)



def main(args=None):
    rclpy.init(args=args)
    node = SoundFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()