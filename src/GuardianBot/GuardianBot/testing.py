#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import numpy as np
import math
import time

class CompassSoundFollower(Node):

    def __init__(self):
        super().__init__('sound_follower')

        # QoS Profiles
        lidar_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        odom_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)

        # --- SUBSCRIPTIONS ---
        self.create_subscription(Float32, "/patrol_state", self.state_cb, 10)
        self.create_subscription(Float32, "/sound_direction", self.sound_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.lidar_cb, lidar_qos)
        # NEW: Subscribe to Odometry to know our real angle
        self.create_subscription(Odometry, "/odom", self.odom_cb, odom_qos)
        
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # --- STATE ---
        self.is_active = False
        self.current_yaw = 0.0          # Robot's current global angle
        self.target_global_yaw = 0.0    # The angle we want to drive towards (Global)
        self.last_sound_time = 0.0
        self.scan_data = None
        self.has_odom = False

        # --- TUNING ---
        self.persistence_time = 4.0     # Drive for 4s after sound stops
        self.max_speed = 0.3
        
        # Obstacle Params
        self.influence_dist = 0.8
        self.stop_dist = 0.25
        self.repulsion_gain = 1.0       # Push away from walls
        self.attraction_gain = 2.0      # Pull towards sound target

        self.prev_target_angle = 0.0    # For smoothing steering
        self.alpha = 0.25               # Smoothing factor

        self.get_logger().info("Compass-Locked Sound Follower started.")

    def state_cb(self, msg: Float32):
        if msg.data == 1.0:
            self.is_active = True
        else:
            self.is_active = False
            self.cmd_pub.publish(Twist()) # Stop immediately

    def odom_cb(self, msg: Odometry):
        # Convert Quaternion to Yaw (Angle in radians)
        q = msg.pose.pose.orientation
        # Standard formula to get yaw from quaternion
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.has_odom = True

    def sound_cb(self, msg: Float32):
        if not self.has_odom:
            return

        # 1. Get sound angle relative to robot (Degrees -> Radians)
        sound_rel_rad = np.deg2rad(msg.data)
        
        # 2. Calculate GLOBAL target angle
        # Target = Current Heading + Sound Direction
        # This "locks" the direction in the world frame
        self.target_global_yaw = self.current_yaw + sound_rel_rad
        self.last_sound_time = time.time()

    def lidar_cb(self, msg: LaserScan):
        self.scan_data = msg
        self.control_loop()

    def control_loop(self):
        if not self.is_active or self.scan_data is None or not self.has_odom:
            return

        twist = Twist()
        
        # Check if we are still within the "Persistence Time" (e.g. 4 seconds)
        time_since_sound = time.time() - self.last_sound_time
        if time_since_sound > self.persistence_time:
            # Time is up, stop moving
            self.cmd_pub.publish(Twist())
            return

        # --- 1. CALCULATE ATTRACTIVE VECTOR (Towards Locked Global Angle) ---
        # Instead of turning blindly, we compare our Current Yaw to the Target Global Yaw
        error_yaw = self.target_global_yaw - self.current_yaw
        
        # Normalize error to be between -pi and +pi
        error_yaw = math.atan2(math.sin(error_yaw), math.cos(error_yaw))

        # Create a vector pointing towards that error
        attractive_x = math.cos(error_yaw) * self.attraction_gain
        attractive_y = math.sin(error_yaw) * self.attraction_gain

        # --- 2. CALCULATE REPULSIVE VECTOR (Obstacles) ---
        ranges = np.array(self.scan_data.ranges)
        ranges = np.where(ranges < self.scan_data.range_min, 10.0, ranges)
        ranges = np.where(np.isinf(ranges), 10.0, ranges)
        angles = np.arange(len(ranges)) * self.scan_data.angle_increment + self.scan_data.angle_min

        # Emergency Stop
        front_cone = ranges[np.abs(angles) < np.deg2rad(30)]
        if len(front_cone) > 0 and np.min(front_cone) < self.stop_dist:
            self.cmd_pub.publish(Twist()) # Stop
            return

        # Repulsion Logic
        repulsive_x, repulsive_y = 0.0, 0.0
        mask = ranges < self.influence_dist
        if np.any(mask):
            r = ranges[mask]
            a = angles[mask]
            forces = 1.0 / (r**2)
            fx = -np.sum(forces * np.cos(a))
            fy = -np.sum(forces * np.sin(a))
            
            # Cap repulsion
            mag = np.hypot(fx, fy)
            if mag > 0:
                scale = min(mag, 2.5) / mag
                repulsive_x = (fx * scale) * self.repulsion_gain
                repulsive_y = (fy * scale) * self.repulsion_gain

        # --- 3. COMBINE AND DRIVE ---
        final_x = attractive_x + repulsive_x
        final_y = attractive_y + repulsive_y

        target_angle = math.atan2(final_y, final_x)
        
        # Smoothing
        smooth_target = (self.alpha * target_angle) + ((1.0 - self.alpha) * self.prev_target_angle)
        self.prev_target_angle = smooth_target

        # Simple speed logic
        turn_factor = max(0.0, 1.0 - (abs(smooth_target) / math.pi))
        twist.linear.x = self.max_speed * (0.2 + 0.8 * turn_factor)
        twist.angular.z = max(min(smooth_target * 2.0, 1.5), -1.5)

        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = CompassSoundFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()