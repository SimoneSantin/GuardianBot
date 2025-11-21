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

        # Subscriptions and publisher
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # Internal state
        self.sound_angle = 0.0       # degrees (by default)
        self.last_sound_time = 0.0

        # Parameters (tune these for your robot)
        self.sound_timeout = 2.0           # seconds to consider sound "fresh"
        self.safe_distance = 0.50          # m: lateral safe distance
        self.forward_speed = 0.18          # m/s: forward cruising speed
        self.turn_k = 0.10                 # steering gain (applied to angle in radians)
        self.angle_sign = 1.0              # set to -1.0 if sound angle sign is inverted
        self.max_angular = 1.2             # rad/s clamp for angular velocity
        self.avoid_turn_speed = 0.8        # rad/s used during avoidance turns
        self.avoid_backup_speed = -0.12    # m/s used for backing up
        self.avoid_front_threshold_enter = 0.40  # m: enter front avoidance
        self.avoid_front_threshold_exit = 0.55   # m: exit front avoidance (hysteresis)
        self.scan_window_fraction = 0.025  # fraction of scan to use around direction indices
        self.far_range = 10.0              # substitute for invalid range measurements

        # Hysteresis state
        self.in_front_avoid = False

        self.get_logger().info("SoundFollower node started (improved).")

    # Sound callback
    def sound_cb(self, msg: Float32):
        # Expecting angle in degrees (adjust if your microphone gives radians)
        self.sound_angle = float(msg.data)
        self.last_sound_time = time.time()
        self.get_logger().info(f"[SOUND] angle = {self.sound_angle:.1f}°")

    # LIDAR callback
    def lidar_cb(self, msg: LaserScan):
        # Convert to numpy array with float dtype
        ranges = np.array(msg.ranges, dtype=float)
        n = ranges.size
        if n == 0:
            return

        # Replace invalid readings (<=0, nan, inf) with a big "far" value
        invalid = (~np.isfinite(ranges)) | (ranges <= 0.0)
        if np.any(invalid):
            ranges[invalid] = self.far_range

        # Compute windows (number of samples)
        window = max(1, int(self.scan_window_fraction * n))
        mid = n // 2
        idx_left = n // 4
        idx_right = -n // 4

        # Safely slice windows around indices (clamp endpoints)
        def sector_median(center_idx):
            start = max(0, center_idx - window)
            end = min(n, center_idx + window + 1)
            return float(np.median(ranges[start:end]))

        front = sector_median(mid)
        left = sector_median(idx_left)
        right = sector_median(idx_right)

        # Diagnostic logging (reduced frequency to avoid spamming)
        now = time.time()
        if int(now) % 5 == 0:  # every ~second depending on timing, not exact
            self.get_logger().debug(f"[LIDAR] front={front:.2f} left={left:.2f} right={right:.2f}")

        twist = Twist()

        # 1) Front avoidance with hysteresis
        if not self.in_front_avoid and front < self.avoid_front_threshold_enter:
            self.in_front_avoid = True
            self.get_logger().warn("[AVOID] ENTER front avoidance: backing + turning")

        if self.in_front_avoid:
            # continue avoidance until clear by exit threshold
            if front > self.avoid_front_threshold_exit:
                self.in_front_avoid = False
                self.get_logger().info("[AVOID] EXIT front avoidance: clear")
            else:
                # Back up and turn away from the closest side
                twist.linear.x = self.avoid_backup_speed
                # choose turn direction: turn away from closer side (left < right → turn right)
                if left < right:
                    twist.angular.z = -abs(self.avoid_turn_speed)
                    self.get_logger().warn("[AVOID] FRONT: closer on LEFT → turning RIGHT")
                else:
                    twist.angular.z = abs(self.avoid_turn_speed)
                    self.get_logger().warn("[AVOID] FRONT: closer on RIGHT → turning LEFT")
                self.cmd_pub.publish(twist)
                return

        # 2) Side avoidance (if obstacles too close on sides)
        # give priority to the closer obstacle
        if left < self.safe_distance or right < self.safe_distance:
            if left < right:
                twist.linear.x = 0.0
                twist.angular.z = -abs(self.avoid_turn_speed)
                self.get_logger().warn("[AVOID] LEFT obstacle → turning RIGHT")
            else:
                twist.linear.x = 0.0
                twist.angular.z = abs(self.avoid_turn_speed)
                self.get_logger().warn("[AVOID] RIGHT obstacle → turning LEFT")
            self.cmd_pub.publish(twist)
            return

        # 3) Follow sound if fresh
        time_since_sound = time.time() - self.last_sound_time
        if time_since_sound < self.sound_timeout:
            # Convert degrees to radians and apply sign parameter
            angle_rad = np.deg2rad(self.sound_angle) * self.angle_sign

            # Proportional steering
            ang = angle_rad * self.turn_k

            # Clamp angular velocity
            ang = max(-self.max_angular, min(self.max_angular, ang))

            twist.linear.x = self.forward_speed
            twist.angular.z = ang

            self.get_logger().info(f"[FOLLOW] sound={self.sound_angle:.1f}° rad={angle_rad:.3f} cmd_ang={ang:.3f} v={twist.linear.x:.2f}")
        else:
            # 4) Search mode: rotate slowly in place to find the sound
            twist.linear.x = 0.0
            twist.angular.z = 0.30
            self.get_logger().info("[SEARCH] No recent sound → rotating slowly")

        # Publish command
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
