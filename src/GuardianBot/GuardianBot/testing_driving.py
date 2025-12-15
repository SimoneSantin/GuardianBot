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

        # ==========================================
        #       INSTELLINGEN
        # ==========================================
        self.FACTOR_GELUID   = 1.0    
        self.FACTOR_OBSTAKEL = -1.0   
        # ==========================================

        # --- STATE ---
        self.is_active = False          
        self.sound_angle = 0.0
        self.last_sound_time = 0.0
        
        # --- TUNING ---
        self.sound_timeout = 1.0        
        self.persistence_time = 2.0     
        self.normal_speed = 0.22
        self.creep_speed = 0.10         
        self.turn_k = 0.03              
        
        # --- OBSTACLE PARAMETERS ---
        self.scan_front_deg = 45        
        self.scan_side_deg = 75         # Lekker breed kijken
        
        self.dist_critical = 0.35       # Echte noodstop
        self.dist_warning = 1.10        # Waarschuwing zone
        
        self.blind_spot = 0.25          

        self.get_logger().info("Smart Mixing Logic Started. (Sound can help Avoidance)")

    def state_cb(self, msg: Float32):
        if msg.data == 1.0:
            if not self.is_active: self.get_logger().info("✅ ACTIVATED")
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
        if not self.is_active:
            self.cmd_pub.publish(Twist()) 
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
        
        # We berekenen eerst wat het geluid WIL doen (Ongeacht obstakels)
        # target_sound_turn is positief (Links) of negatief (Rechts)
        time_since_sound = time.time() - self.last_sound_time
        sound_available = (time_since_sound < self.sound_timeout)
        
        raw_sound_turn = 0.0
        if sound_available:
            raw_sound_turn = max(min(self.sound_angle * self.turn_k, 1.0), -1.0)
            # LET OP: We passen hier de FACTOR nog NIET toe, we willen weten: Links of Rechts?
            # ROS Standaard: Positief = Links, Negatief = Rechts

        # ---------------------------------------------------------
        # FASE 1: NOODSTOP (Te dichtbij)
        # ---------------------------------------------------------
        if front < self.dist_critical:
            # Hier mag geluid niks zeggen. Gewoon wegwezen.
            twist.linear.x = 0.0
            raw_avoid = -1.0 if f_left < f_right else 1.0
            twist.angular.z = raw_avoid * self.FACTOR_OBSTAKEL
            self.cmd_pub.publish(twist)
            return

        # ---------------------------------------------------------
        # FASE 2: SLIM UITWIJKEN (Smart Mixing)
        # ---------------------------------------------------------
        in_danger_zone = (front < self.dist_warning or f_left < self.dist_warning or f_right < self.dist_warning)
        
        # Ghost filter voor open ruimtes
        if front > 2.0 and f_left > 0.8 and f_right > 0.8:
            in_danger_zone = False

        if in_danger_zone:
            # We moeten uitwijken, maar mag het geluid helpen?
            twist.linear.x = self.creep_speed
            
            # Stap A: Waar moeten we heen om te overleven?
            # ROS Standaard: -1.0 = Rechts, 1.0 = Links
            preferred_avoid_dir = 0.0
            
            if f_left < f_right:
                preferred_avoid_dir = -0.9 # Obstakel Links -> Wil naar RECHTS
            else:
                preferred_avoid_dir = 0.9  # Obstakel Rechts -> Wil naar LINKS
            
            # Stap B: Check het geluid
            final_turn = preferred_avoid_dir # Standaard: doe wat obstakel zegt

            if sound_available:
                # Hebben geluid en uitwijken dezelfde richting? (Beide + of beide -)
                # Bijv: Obstakel Links (wil rechts, -) EN Geluid is Rechts (-)
                if (preferred_avoid_dir < 0 and raw_sound_turn < 0) or \
                   (preferred_avoid_dir > 0 and raw_sound_turn > 0):
                    
                    # JA! Ze zijn het eens. Gebruik het geluid!
                    # Dit lost jouw probleem op: hij luistert nu naar het geluid 
                    # omdat het geluid hem WEG leidt van het obstakel.
                    final_turn = raw_sound_turn 
                    self.get_logger().info("🤝 AGREEMENT: Sound helps Avoidance!")
                
                else:
                    # NEE! Conflict. Geluid wil ons het obstakel in sturen.
                    # Negeer geluid.
                    # self.get_logger().info("⚔️ CONFLICT: Ignoring Sound, Safety First")
                    pass

            # Stap C: Uitvoeren (Pas hier de factor toe)
            # Omdat we preferred_avoid_dir in ROS standaard berekenden, moeten we nu
            # kijken of we de OBSTAKEL of GELUID factor gebruiken.
            # Omdat de logica hierboven op 'ontwijking' gebaseerd is, gebruiken we FACTOR_OBSTAKEL
            # (Of de geluid-versie als die overeenkwam).
            
            # Omdat je FACTOR_OBSTAKEL = -1.0 is en FACTOR_GELUID = 1.0
            # Moeten we even opletten.
            
            # Als we kiezen voor safety (preferred_avoid_dir):
            if final_turn == preferred_avoid_dir:
                 twist.angular.z = final_turn * self.FACTOR_OBSTAKEL
            else:
                 # Als we kiezen voor geluid (raw_sound_turn):
                 twist.angular.z = final_turn * self.FACTOR_GELUID

        # ---------------------------------------------------------
        # FASE 3: ALLEEN GELUID (Vrij baan)
        # ---------------------------------------------------------
        else:
            if sound_available:
                twist.linear.x = self.normal_speed
                twist.angular.z = raw_sound_turn * self.FACTOR_GELUID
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