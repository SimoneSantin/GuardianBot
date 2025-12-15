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

        # --- SUBSCRIPTIONS ---
        self.create_subscription(Float32, "/patrol_state", self.state_cb, 10)
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, 10)
        
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.patrol_pub = self.create_publisher(Float32, "/patrol_state", 10)

        # ==========================================
        #       SETTINGS
        # ==========================================
        self.FACTOR_GELUID   = 1.0    
        self.FACTOR_OBSTAKEL = -1.0   
        # ==========================================

        # --- STATE ---
        self.is_active = False          
        self.sound_angle = 0.0
        self.last_sound_time = 0.0
        
        # --- TIMEOUT SETTING ---
        self.patrol_switch_timeout = 6.0 
        
        # --- ANTI-WIGGLE MEMORY ---
        self.is_avoiding = False        
        self.sticky_direction = 0.0     
        
        # --- TUNING ---
        self.sound_timeout = 1.0        
        self.normal_speed = 0.22
        self.creep_speed = 0.12         
        self.turn_k = 0.03              
        
        # --- OBSTACLE PARAMETERS ---
        # Look narrowly (35 deg) so side walls don't trigger "Front" panic
        self.scan_front_deg = 35        
        self.scan_side_deg = 80         
        
        self.dist_critical = 0.30       # Emergency Stop
        
        # [TUNNEL VISION] Only trigger Avoidance if FRONT is blocked
        self.dist_trigger_front  = 0.90 
        self.dist_reset          = 1.20 # Reset when we have space again
        
        # [SIDE GUARD] Minimum distance required to turn into a direction
        self.dist_side_safe      = 0.55

        self.blind_spot = 0.25          

        self.get_logger().info("Tunnel Logic + Side Guard Started.")

    def state_cb(self, msg: Float32):
        if msg.data == 1.0:
            if not self.is_active: 
                self.get_logger().info("✅ ACTIVATED")
                self.last_sound_time = time.time()
            self.is_active = True
        else:
            if self.is_active: self.get_logger().info("⛔ DEACTIVATED")
            self.is_active = False

    def sound_cb(self, msg: Float32):
        self.sound_angle = msg.data
        self.last_sound_time = time.time()

    def get_sector_min(self, ranges, angle_min, angle_inc, start_deg, end_deg):
        n = len(ranges)
        start_rad = math.radians(start_deg)
        end_rad = math.radians(end_deg)
        start_idx = int((start_rad - angle_min) / angle_inc) % n
        end_idx   = int((end_rad - angle_min) / angle_inc) % n
        if start_idx < end_idx: sector = ranges[start_idx:end_idx]
        else: sector = np.concatenate((ranges[start_idx:], ranges[:end_idx]))
        if len(sector) == 0: return 10.0
        return np.min(sector)

    def lidar_cb(self, msg: LaserScan):
        if not self.is_active: return

        # 0. TIMEOUT CHECK
        if (time.time() - self.last_sound_time) > self.patrol_switch_timeout:
            self.get_logger().warn(f"⏳ Silence -> Patrol Mode")
            msg = Float32(); msg.data = 0.0
            self.patrol_pub.publish(msg)
            self.cmd_pub.publish(Twist())
            self.is_active = False
            return

        # 1. DATA FILTERING
        raw_ranges = np.array(msg.ranges)
        clean_ranges = np.nan_to_num(raw_ranges, nan=10.0, posinf=10.0, neginf=10.0)
        ranges = np.where(clean_ranges < self.blind_spot, 10.0, clean_ranges)

        # 2. SECTOREN
        front = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, -self.scan_front_deg, self.scan_front_deg)
        f_left = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, self.scan_front_deg, self.scan_side_deg)
        f_right = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, -self.scan_side_deg, -self.scan_front_deg)

        twist = Twist()
        
        # ---------------------------------------------------------
        # FASE 0: TUNNEL LOGIC (State Machine)
        # ---------------------------------------------------------
        
        if self.is_avoiding:
            # We are currently in "Avoid Mode".
            # We ONLY stop avoiding if the FRONT is wide open again.
            if front > self.dist_reset:
                self.is_avoiding = False
                self.get_logger().info("✨ Front Clear - Resuming Sound")
        else:
            # We are driving normally.
            # We ONLY start avoiding if the FRONT is blocked.
            # (We ignore sides here to prevent wiggling in hallways)
            if front < self.dist_trigger_front:
                self.is_avoiding = True
                self.get_logger().info(f"⚠️ Front Blocked ({front:.2f}m) -> Avoiding")
                
                # Choose direction: Go to the side with more space
                if f_left < f_right:
                    self.sticky_direction = -0.9 # Go Right
                else:
                    self.sticky_direction = 0.9  # Go Left

        # ---------------------------------------------------------
        # FASE 1: CRITICAL STOP (Safety First)
        # ---------------------------------------------------------
        if front < self.dist_critical:
            twist.linear.x = 0.0
            raw_avoid = -1.0 if f_left < f_right else 1.0
            twist.angular.z = raw_avoid * self.FACTOR_OBSTAKEL
            self.cmd_pub.publish(twist)
            return

        # ---------------------------------------------------------
        # FASE 2: EXECUTE AVOIDANCE (Ignore Sound)
        # ---------------------------------------------------------
        if self.is_avoiding:
            # If we are avoiding, we ignore sound to ensure we don't crash.
            twist.linear.x = self.creep_speed
            
            # Use the sticky direction we decided earlier
            turn_cmd = self.sticky_direction
            
            # Simple check: If we want to go Right, but Right is ALSO blocked, stop turning.
            # This prevents grinding against a wall while avoiding.
            if self.sticky_direction < 0 and f_right < 0.35:
                turn_cmd = 0.0 # Go straight instead
            elif self.sticky_direction > 0 and f_left < 0.35:
                turn_cmd = 0.0 # Go straight instead

            # Apply factor (Obstacle is -1.0)
            if turn_cmd == self.sticky_direction:
                twist.angular.z = turn_cmd * self.FACTOR_OBSTAKEL
            else:
                 twist.angular.z = 0.0

        # ---------------------------------------------------------
        # FASE 3: FOLLOW SOUND (With SIDE GUARD)
        # ---------------------------------------------------------
        else:
            time_since_sound = time.time() - self.last_sound_time
            if time_since_sound < self.sound_timeout:
                raw_sound_turn = max(min(self.sound_angle * self.turn_k, 1.0), -1.0)
                
                # --- SIDE GUARD LOGIC ---
                # We want to follow sound, BUT we must check if the side is blocked.
                
                safe_turn = raw_sound_turn
                
                # If Sound wants to turn LEFT (> 0.1)
                if raw_sound_turn > 0.1:
                    if f_left < self.dist_side_safe:
                        # Left is blocked! We cannot turn Left.
                        # Drive straight instead (Pass the obstacle)
                        safe_turn = 0.0 
                        
                # If Sound wants to turn RIGHT (< -0.1)
                elif raw_sound_turn < -0.1:
                    if f_right < self.dist_side_safe:
                        # Right is blocked! We cannot turn Right.
                        # Drive straight instead
                        safe_turn = 0.0

                twist.angular.z = safe_turn * self.FACTOR_GELUID
                twist.linear.x = self.normal_speed
                
            elif time_since_sound < self.persistence_time:
                twist.linear.x = self.normal_speed
                twist.angular.z = 0.0
            else:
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