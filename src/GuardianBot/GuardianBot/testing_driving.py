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

        # --- STATE ---
        self.is_active = False          
        self.sound_angle = 0.0
        self.last_sound_time = 0.0
        
        # --- TUNING PARAMETERS ---
        self.sound_timeout = 1.0        
        self.persistence_time = 2.0     
        
        self.normal_speed = 0.22
        self.creep_speed = 0.10         # Langzamer rijden bij obstakels
        self.turn_k = 0.03              # Iets zachter draaien naar geluid (minder overshoot)
        
        # --- OBSTACLE PARAMETERS ---
        # We werken nu met graden (Degrees) in plaats van harde indexen
        self.scan_front_deg = 20        # Kegel voor (totaal 40 graden)
        self.scan_side_deg = 60         # Kegel zijkant
        
        self.dist_critical = 0.30       # NOODSTOP / ACHTERUIT
        self.dist_warning = 0.60        # LANGZAAM / WEGDRAAIEN
        self.dist_clear = 0.70          # VRIJ BAAN (Hysteresis buffer)

        self.backing_up = False         # State flag om trillen te voorkomen

        self.get_logger().info("Improved Turn & Go started. Waiting for State 1.0...")

    def state_cb(self, msg: Float32):
        if msg.data == 1.0:
            if not self.is_active:
                self.get_logger().info("ACTIVATED: Sound Following Mode")
                self.backing_up = False
            self.is_active = True
        else:
            if self.is_active:
                self.get_logger().info("DEACTIVATED: Stopping")
            self.is_active = False

    def sound_cb(self, msg: Float32):
        self.sound_angle = msg.data
        self.last_sound_time = time.time()

    def get_sector_min(self, ranges, angle_min, angle_inc, start_deg, end_deg):
        """
        Hulppunt: Berekent de minimale afstand in een specifieke hoeksector (in graden).
        """
        n = len(ranges)
        # Converteer graden naar indexen
        # We gaan ervan uit dat index N/2 recht vooruit is (180 graden setup)
        # Of index 0 is vooruit. Dit hangt af van de LiDAR. 
        # Voor de meeste 'standaard' Turtlebot scans: array is 0..360 of -180..+180
        # Hier gebruiken we de logica: Midpoint is vooruit (0 graden in array-ruimte)
        
        mid = n // 2
        rad_per_idx = angle_inc
        
        # Indices berekenen t.o.v. het midden
        idx_start = mid + int(math.radians(start_deg) / rad_per_idx)
        idx_end   = mid + int(math.radians(end_deg) / rad_per_idx)
        
        # Zorg dat indices binnen de array blijven
        idx_start = max(0, min(n, idx_start))
        idx_end   = max(0, min(n, idx_end))
        
        # Zorg dat start < end
        if idx_start > idx_end:
            idx_start, idx_end = idx_end, idx_start
            
        sector = ranges[idx_start:idx_end]
        
        if len(sector) == 0:
            return 10.0
            
        return np.min(sector)

    def lidar_cb(self, msg: LaserScan):
        # 1. STOP ALS NIET ACTIEF
        if not self.is_active:
            self.cmd_pub.publish(Twist()) # Stuur 0
            return

        # 2. DATA OPSCHONEN
        # Vervang 0.0 (fout) en inf door een veilige grote waarde (10m)
        raw_ranges = np.array(msg.ranges)
        ranges = np.where(raw_ranges < 0.05, 10.0, raw_ranges) # Filter ruis dichtbij
        ranges = np.nan_to_num(ranges, nan=10.0, posinf=10.0, neginf=10.0)

        # 3. SECTOREN BEPALEN (Dynamisch op basis van LiDAR specs)
        # Front: -20 tot +20 graden
        front = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, -self.scan_front_deg, self.scan_front_deg)
        
        # Front-Left: +20 tot +60 graden
        f_left = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, self.scan_front_deg, self.scan_side_deg)
        
        # Front-Right: -60 tot -20 graden
        f_right = self.get_sector_min(ranges, msg.angle_min, msg.angle_increment, -self.scan_side_deg, -self.scan_front_deg)

        twist = Twist()

        # -------------------------------------------------------
        # LOGICA: PRIORITEITEN STACK
        # -------------------------------------------------------

        # FASE 1: CRITICAL (Blijven in achteruit tot we weer veilig zijn)
        if self.backing_up:
            if front > self.dist_clear:
                self.backing_up = False # Kust is veilig, ga weer vooruit
            else:
                # Blijf achteruit rijden en draaien
                twist.linear.x = -0.15
                # Draai weg van het dichtste obstakel
                if f_left < f_right:
                    twist.angular.z = -0.8 # Obstakel links -> draai rechts
                else:
                    twist.angular.z = 0.8  # Obstakel rechts -> draai links
                self.cmd_pub.publish(twist)
                return

        # FASE 2: DETECTIE NOODSITUATIE
        if front < self.dist_critical:
            self.get_logger().warn(f"CRITICAL: {front:.2f}m! Backing up.")
            self.backing_up = True
            return # Volgende loop pakt de backing_up logica op

        # FASE 3: OBSTAKEL VERMIJDING (Proportioneel)
        # We zijn niet aan het botsen, maar er is iets in de buurt (< 0.6m)
        obstacle_detected = False
        avoid_turn = 0.0

        if front < self.dist_warning:
            obstacle_detected = True
            # Hoe dichterbij, hoe scherper we draaien.
            # We kijken of links of rechts meer ruimte heeft.
            if f_left > f_right:
                avoid_turn = 0.8  # Ga naar links
            else:
                avoid_turn = -0.8 # Ga naar rechts
                
        elif f_left < self.dist_warning:
            obstacle_detected = True
            avoid_turn = -0.5 # Iets links -> stuur rechts
            
        elif f_right < self.dist_warning:
            obstacle_detected = True
            avoid_turn = 0.5  # Iets rechts -> stuur links

        # FASE 4: SAMENVOEGEN MET GELUID
        if obstacle_detected:
            # Als er een obstakel is, negeren we het geluid gedeeltelijk
            # en focussen we op overleven.
            twist.linear.x = self.creep_speed
            twist.angular.z = avoid_turn
            self.get_logger().info(f"AVOIDING: Front={front:.2f} Turn={avoid_turn}")
        
        else:
            # FASE 5: VRIJ BAAN -> VOLG GELUID
            time_since_sound = time.time() - self.last_sound_time
            
            if time_since_sound < self.sound_timeout:
                # Geluid is vers
                twist.linear.x = self.normal_speed
                # Converteer graden naar radialen voor sturing
                target_z = self.sound_angle * self.turn_k 
                # Clamp rotatie snelheid
                twist.angular.z = max(min(target_z, 1.0), -1.0)
                
            elif time_since_sound < self.persistence_time:
                # Geen geluid, maar blijf even rechtdoor rijden
                twist.linear.x = self.normal_speed
                twist.angular.z = 0.0
            else:
                # Stilte -> Stop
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