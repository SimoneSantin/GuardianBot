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

        # SUBSCRIBE
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)

        # PUBLISH
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # Internal state
        self.last_heard_angle = None
        self.last_sound_time = 0.0

        self.in_motion_phase = False
        self.motion_start_time = 0.0
        self.motion_duration = 3.5  # try shorter (3.5 sec ≈ 0.7m)

        # Parameters
        self.sound_timeout = 3.0
        self.safe_distance = 0.40
        self.front_threshold = 0.30

        self.forward_speed = 0.22
        self.turn_k = 0.012
        self.search_turn_speed = 0.50  # MORE NOTICEABLE

        self.backup_speed = -0.15
        self.avoid_turn_speed = 0.8

        self.get_logger().info("SoundFollower diagnostic version started.")


    def sound_cb(self, msg: Float32):
        angle = msg.data
        self.last_sound_time = time.time()
        self.last_heard_angle = angle
        self.in_motion_phase = False

        self.get_logger().info(f"[SOUND] New angle: {angle:.1f}°")


    def lidar_cb(self, msg: LaserScan):

        twist = Twist()

        # Parse LIDAR
        ranges = np.nan_to_num(np.array(msg.ranges), nan=10.0, posinf=10.0)
        n = len(ranges)

        front = ranges[n // 2]
        left  = ranges[n // 4]
        right = ranges[-n // 4]

        self.get_logger().info(
            f"[LIDAR] front={front:.2f}  left={left:.2f}  right={right:.2f}"
        )

        # ---------------------------
        # OBSTACLE AVOIDANCE
        # ---------------------------
        if front < self.front_threshold:
            twist.linear.x = self.backup_speed
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            self.get_logger().warn("[AVOID] FRONT")
            return

        if left < self.safe_distance:
            twist.angular.z = -self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            self.get_logger().warn("[AVOID] LEFT")
            return

        if right < self.safe_distance:
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            self.get_logger().warn("[AVOID] RIGHT")
            return

        # ---------------------------
        # MOTION PHASE
        # ---------------------------
        if self.in_motion_phase:
            elapsed = time.time() - self.motion_start_time

            if elapsed < self.motion_duration:
                twist.linear.x = self.forward_speed
                twist.angular.z = np.deg2rad(self.last_heard_angle) * self.turn_k

                self.cmd_pub.publish(twist)
                self.get_logger().info(
                    f"[MOVE] angle={self.last_heard_angle:.1f}° "
                    f"time={elapsed:.1f}/{self.motion_duration}"
                )
                return

            # stop after 1m
            self.in_motion_phase = False
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.cmd_pub.publish(twist)
            self.get_logger().info("[MOVE] Finished 1m step")
            return

        # ---------------------------
        # START NEW MOVE IF SOUND
        # ---------------------------
        if self.last_heard_angle is not None:
            if (time.time() - self.last_sound_time) < self.sound_timeout:

                self.in_motion_phase = True
                self.motion_start_time = time.time()

                self.get_logger().info(
                    f"[START MOVE] toward {self.last_heard_angle:.1f}°"
                )
                return

        # ---------------------------
        # SEARCH MODE
        # ---------------------------
        twist.linear.x = 0.0
        twist.angular.z = self.search_turn_speed
        self.cmd_pub.publish(twist)
        self.get_logger().info("[SEARCH] scanning...")


def main(args=None):
    rclpy.init(args=args)
    node = SoundFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
