#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import numpy as np
import time
import math

class BetterTurnAndGo(Node):

    def __init__(self):
        super().__init__('sound_follower')

        # Create subscriptions
        self.create_subscription(Float32, "/patrol_state", self.state_cb, 10)
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)
        
        # Create publishers
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.patrol_pub = self.create_publisher(Float32, "/patrol_state", 10)

        # Settings for motor direction inversion 
        self.FACTOR_GELUID   = 1.0    
        self.FACTOR_OBSTAKEL = -1.0   

        # Internal state variables
        self.is_active = False          
        self.sound_angle = 0.0
        self.last_sound_time = 0.0
        
        # Parameters
        self.sound_timeout = 1.0        # How long the sound signal remains valid
        self.persistence_time = 2.0     # How long to keep driving after sound stops
        self.auto_deactivate_time = 8.0 # Time without sound before the robot stops (timeout) and returns to patrolling

        self.normal_speed = 0.22
        self.creep_speed = 0.10         
        self.turn_k = 0.03              
        
        # LIDAR settings
        self.scan_front_deg = 45        
        self.scan_side_deg = 75         
        
        self.dist_critical = 0.35       # Distance for emergency stop
        self.dist_warning = 1.10        # Distance to start avoiding
        self.blind_spot = 0.25          

        self.get_logger().info("Sound follower node started")

    def state_cb(self, msg: Float32):
        # Activate or deactivate the robot based on patrol_state
        if msg.data == 1.0:
            if not self.is_active: 
                self.get_logger().info("System activated")
                self.last_sound_time = time.time() # Reset timer upon activation
            self.is_active = True
        else:
            if self.is_active: self.get_logger().info("System deactivated")
            self.is_active = False

    def sound_cb(self, msg: Float32):
        # Store the sound angle and update the timestamp
        self.sound_angle = msg.data
        self.last_sound_time = time.time()

    def get_sector_min(self, ranges, angle_min, angle_inc, start_deg, end_deg):
        # Helper function to find the minimum distance in a specific degree sector
        n = len(ranges)
        start_rad = math.radians(start_deg)
        end_rad = math.radians(end_deg)
        
        # Convert angles to array indices for further logic
        start_idx = int((start_rad - angle_min) / angle_inc) % n
        end_idx   = int((end_rad - angle_min) / angle_inc) % n
        
        if start_idx < end_idx: 
            sector = ranges[start_idx:end_idx]
        else: 
            sector = np.concatenate((ranges[start_idx:], ranges[:end_idx]))
            
        if len(sector) == 0: return 10.0
        return np.min(sector)

    def lidar_cb(self, msg: LaserScan):
        # 1. Check for timeout: if no sound is heard for too long, deactivate
        if self.is_active and (time.time() - self.last_sound_time > self.auto_deactivate_time):
            self.get_logger().info(f"Timeout: no sound for {self.auto_deactivate_time}s. Deactivating.")
            
            # Send 0.0 to patrol_state and stop the motors
            state_msg = Float32()
            state_msg.data = 0.0
            self.patrol_pub.publish(state_msg)
            self.cmd_pub.publish(Twist())
            self.is_active = False
            return

        if not self.is_active:
            self.cmd_pub.publish(Twist()) 
            return

        # 2. Filter the raw scan data
        raw_ranges = np.array(msg.ranges)
        clean_ranges = np.nan_to_num(raw_ranges, nan=10.0, posinf=10.0, neginf=10.0)
        # Filter values that are too close (measurement errors/blind spot)
        ranges = np.where(clean_ranges < self.blind_spot, 10.0, clean_ranges)

        # 3. Determine distances in sectors (front, front-left, front-right)
        front = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, -self.scan_front_deg, self.scan_front_deg)
        f_left = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, self.scan_front_deg, self.scan_side_deg)
        f_right = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, -self.scan_side_deg, -self.scan_front_deg)

        twist = Twist()
        
        # Determine if sound was detected recently
        time_since_sound = time.time() - self.last_sound_time
        sound_available = (time_since_sound < self.sound_timeout)
        
        raw_sound_turn = 0.0
        if sound_available:
            # Calculate steering action based on sound angle (clamped between -1 and 1)
            raw_sound_turn = max(min(self.sound_angle * self.turn_k, 1.0), -1.0)

        # Situation 1: Emergency stop
        if front < self.dist_critical:
            twist.linear.x = 0.0
            # Turn away from the closest obstacle
            raw_avoid = -1.0 if f_left < f_right else 1.0
            twist.angular.z = raw_avoid * self.FACTOR_OBSTAKEL
            self.cmd_pub.publish(twist)
            return

        # Situation 2: Obstacle avoidance
        in_danger_zone = (front < self.dist_warning or f_left < self.dist_warning or f_right < self.dist_warning)
        
        # Filter for false positives in open space
        if front > 2.0 and f_left > 0.8 and f_right > 0.8:
            in_danger_zone = False

        if in_danger_zone:
            twist.linear.x = self.creep_speed
            
            # Determine preferred direction based on LIDAR (-1 is right, 1 is left)
            preferred_avoid_dir = -0.9 if f_left < f_right else 0.9
            
            final_turn = preferred_avoid_dir 

            # If sound is available, check if it matches the safe direction
            if sound_available:
                # If both point in the same direction (both < 0 or both > 0)
                if (preferred_avoid_dir < 0 and raw_sound_turn < 0) or \
                   (preferred_avoid_dir > 0 and raw_sound_turn > 0):
                    # It is safe to follow the sound
                    final_turn = raw_sound_turn 
            
            # Apply the correct steering factor (this was inverted dor some reason)
            if final_turn == preferred_avoid_dir:
                 twist.angular.z = final_turn * self.FACTOR_OBSTAKEL
            else:
                 twist.angular.z = final_turn * self.FACTOR_GELUID

        # Situation 3: Clear path, follow sound
        else:
            if sound_available:
                twist.linear.x = self.normal_speed
                twist.angular.z = raw_sound_turn * self.FACTOR_GELUID
            elif time_since_sound < self.persistence_time:
                # Continue driving briefly if sound just stopped
                twist.linear.x = self.normal_speed
                twist.angular.z = 0.0
            else:
                # Stop and wait for sound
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