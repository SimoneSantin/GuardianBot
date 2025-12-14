#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import numpy as np
import time

class BetterTurnAndGo(Node):

    def __init__(self):
        super().__init__('sound_follower')

        # --- SUBSCRIPTIONS ---
        self.create_subscription(Float32, "/patrol_state", self.state_cb, 10)
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)
        
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # --- STATE ---
        self.is_active = False          
        self.sound_angle = 0.0
        self.last_sound_time = 0.0
        
        # --- PARAMETERS ---
        self.sound_timeout = 1.0        
        self.persistence_time = 2.0     
        
        self.forward_speed = 0.22
        self.turn_k = 0.5               
        
        # --- IMPROVED OBSTACLE PARAMETERS ---
        self.safe_distance = 0.40       # Increased from 0.35
        self.front_threshold = 0.35     # Stop earlier (was 0.30)
        
        self.avoid_turn_speed = 0.8
        self.avoid_backup_speed = -0.15

        self.get_logger().info("Better Turn & Go started. Waiting for State 1.0...")

    def state_cb(self, msg: Float32):
        # Update state immediately
        if msg.data == 1.0:
            if not self.is_active:
                self.get_logger().info("ACTIVATED: Sound Following Mode")
            self.is_active = True
        else:
            if self.is_active:
                self.get_logger().info("DEACTIVATED: Stopping Immediately")
            self.is_active = False
            # We will handle the actual stopping in the loop to be safe

    def sound_cb(self, msg: Float32):
        self.sound_angle = msg.data
        self.last_sound_time = time.time()

    def lidar_cb(self, msg: LaserScan):
        # --- 1. INSTANT STOP FIX ---
        # If we are deactivated, FORCE the robot to stop by sending 0.0
        if not self.is_active:
            stop_msg = Twist()
            stop_msg.linear.x = 0.0
            stop_msg.angular.z = 0.0
            self.cmd_pub.publish(stop_msg)
            return

        # --- 2. IMPROVED SENSOR PROCESSING ---
        ranges = np.nan_to_num(np.array(msg.ranges), nan=10.0, posinf=10.0, neginf=10.0)
        n = len(ranges)
        mid = n // 2
        
        # --- FIX: WIDER SECTORS (NO BLIND SPOTS) ---
        # Before: 30 rays (gap) 40 rays
        # Now:    60 rays (connected) 80 rays
        
        # Front: +/- 30 indices (Wider cone)
        # 
        front_ranges = ranges[max(0, mid - 30) : min(n, mid + 30)]
        front = np.min(front_ranges) if len(front_ranges) > 0 else 10.0
        
        # Left: From end of Front to Side (+30 to +110)
        left_ranges = ranges[max(0, mid + 30) : min(n, mid + 110)]
        left = np.min(left_ranges) if len(left_ranges) > 0 else 10.0
        
        # Right: From end of Front to Side (-110 to -30)
        right_ranges = ranges[max(0, mid - 110) : max(0, mid - 30)]
        right = np.min(right_ranges) if len(right_ranges) > 0 else 10.0

        twist = Twist()

        # -------------------------------------------------------
        # PRIORITY 1: OBSTACLE AVOIDANCE
        # -------------------------------------------------------
        
        if front < self.front_threshold:
            self.get_logger().info(f"AVOID: Front ({front:.2f}m) -> Smart Backup")
            twist.linear.x = self.avoid_backup_speed
            
            # --- FIX: SMART BACKUP ---
            # Don't just turn left. Turn towards the open space.
            # If Left is blocked, turn Right (negative). If Right blocked, turn Left.
            # We look at average space to decide.
            avg_left = np.mean(left_ranges) if len(left_ranges) > 0 else 0
            avg_right = np.mean(right_ranges) if len(right_ranges) > 0 else 0
            
            if avg_left < avg_right:
                # Left is crowded, turn Right (negative)
                twist.angular.z = -self.avoid_turn_speed 
            else:
                # Right is crowded, turn Left (positive)
                twist.angular.z = self.avoid_turn_speed
                
            self.cmd_pub.publish(twist)
            return

        if left < self.safe_distance:
            self.get_logger().info(f"AVOID: Left ({left:.2f}m) -> Turning Right")
            twist.linear.x = 0.05 
            twist.angular.z = -self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        if right < self.safe_distance:
            self.get_logger().info(f"AVOID: Right ({right:.2f}m) -> Turning Left")
            twist.linear.x = 0.05
            twist.angular.z = self.avoid_turn_speed
            self.cmd_pub.publish(twist)
            return

        # -------------------------------------------------------
        # PRIORITY 2: SOUND FOLLOWING
        # -------------------------------------------------------
        
        time_since_sound = time.time() - self.last_sound_time

        if time_since_sound < self.sound_timeout:
            # Fresh Sound -> Turn
            angle_rad = np.deg2rad(self.sound_angle)
            twist.linear.x = self.forward_speed
            twist.angular.z = angle_rad * self.turn_k
            twist.angular.z = max(min(twist.angular.z, 1.0), -1.0)
            self.get_logger().info(f"FOLLOW: Angle {self.sound_angle:.1f}")

        elif time_since_sound < self.persistence_time:
            # Persistence -> Drive Straight
            twist.linear.x = self.forward_speed
            twist.angular.z = 0.0
            self.get_logger().info("PERSIST: Driving Straight...")

        else:
            # Silence -> Stop
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = BetterTurnAndGo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()