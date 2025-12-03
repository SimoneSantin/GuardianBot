#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Directions,TurtleBot4Navigator
from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose

import numpy as np
import time


class SoundFollower(Node):
           


    def __init__(self):
        super().__init__('sound_follower')
        self.navigator = TurtleBot4Navigator()
        self.navigator.waitUntilNav2Active()
        # ---------------- SUBSCRIPTIONS ----------------
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)
        self.create_subscription(Float32, "/person_distance", self.person_cb, 10)

        # ---------------- PUBLISHERS -------------------
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)


        # ---------------- INTERNAL STATE ----------------
        self.sound_angle = 0.0
        self.last_sound_time = 0.0
        self.person_detected = False
        self.nav_goal_sent = False

        # ---------------- PARAMETERS --------------------
        self.sound_timeout = 2.0
        self.safe_distance = 0.35
        self.front_threshold = 0.25
        self.forward_speed = 0.22
        self.turn_k = 0.5
        self.avoid_turn_speed = 0.8
        self.avoid_backup_speed = -0.15

        self.get_logger().info("SoundFollower + Nav2 guidance node started.")


    # -------------------------------------------------------
    # SOUND CALLBACK
    # -------------------------------------------------------
    def sound_cb(self, msg: Float32):
        self.sound_angle = msg.data
        self.last_sound_time = time.time()
        self.get_logger().info(f"[SOUND] angle = {self.sound_angle:.1f}°")


    # -------------------------------------------------------
    # PERSON DETECTION CALLBACK
    # -------------------------------------------------------
    def person_cb(self, msg: Float32):

        if msg.data > 0:   # persona rilevata a una certa distanza
            if not self.person_detected:
                self.get_logger().info("PERSON DETECTED → stopping robot")
            self.person_detected = True


    # -------------------------------------------------------
    # SEND NAV2 GOAL
    # -------------------------------------------------------
    def send_nav_goal(self):

        self.get_logger().info("Sending Nav2 goal to guiding area...")
        self.navigator.startToPose(self.navigator.getPoseStamped([0.45, -3.15],TurtleBot4Directions.EAST))
        


    # -------------------------------------------------------
    # LIDAR CALLBACK (MAIN LOOP)
    # -------------------------------------------------------
    def lidar_cb(self, msg: LaserScan):

        twist = Twist()

        # ------------------ PRIORITY 1: PERSON ------------------
        if self.person_detected:
            # Stop the robot
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.cmd_pub.publish(twist)

            # Send Nav2 goal only once
            if not self.nav_goal_sent:
                self.send_nav_goal()
                self.nav_goal_sent = True

            return

        # ------------------ OBSTACLE AVOIDANCE ------------------
        ranges = np.nan_to_num(
            np.array(msg.ranges),
            nan=10.0,
            posinf=10.0,
            neginf=10.0
        )

        n = len(ranges)
        front = np.min(ranges[n//2 - 10 : n//2 + 10])
        left  = np.min(ranges[n//2 + 40 : n//2 + 80])
        right = np.min(ranges[n//2 - 80 : n//2 - 40])

        if front < self.front_threshold:
            self.get_logger().warn(f"[AVOID] FRONT obstacle ({front:.2f} m)")
            twist.linear.x = self.avoid_backup_speed
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        if left < self.safe_distance:
            self.get_logger().warn(f"[AVOID] LEFT obstacle ({left:.2f} m)")
            twist.linear.x = 0.0
            twist.angular.z = -self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        if right < self.safe_distance:
            self.get_logger().warn(f"[AVOID] RIGHT obstacle ({right:.2f} m)")
            twist.linear.x = 0.0
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        # ------------------ FOLLOW SOUND ------------------
        if time.time() - self.last_sound_time < self.sound_timeout:

            angle_rad = np.deg2rad(self.sound_angle)

            twist.linear.x = self.forward_speed
            twist.angular.z = angle_rad * self.turn_k

            self.get_logger().info(
                f"[FOLLOW] sound={self.sound_angle:.1f}° | turn={twist.angular.z:.3f}"
            )

        else:
            # ------------------ SEARCH MODE ------------------
            twist.linear.x = 0.0
            twist.angular.z = 0.25
            self.get_logger().info("[SEARCH] No recent sound → rotating")

        # Publish motion command
        self.cmd_pub.publish(twist)



def main(args=None):
    rclpy.init(args=args)
    node = SoundFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()