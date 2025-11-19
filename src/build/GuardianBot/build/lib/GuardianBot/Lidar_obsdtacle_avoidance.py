from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import rclpy

class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback,
            10
        )

        self.safe_distance = 0.5  # meter

    def lidar_callback(self, msg):

        ranges = msg.ranges
        n = len(ranges)

        front = ranges[n//2]
        left  = ranges[n//4]
        right = ranges[-n//4]

        self.get_logger().info(
            f"Front={front:.2f}  Left={left:.2f}  Right={right:.2f}"
        )

        twist = Twist()

        if front < self.safe_distance:
            self.get_logger().warn("Obstacle ahead! Turning...")
            twist.linear.x = 0.0
            twist.angular.z = 0.8 

        elif left < self.safe_distance:
            self.get_logger().warn("Obstacle left! Turning right...")
            twist.linear.x = 0.0
            twist.angular.z = -0.8 

        elif right < self.safe_distance:
            self.get_logger().warn("Obstacle right! Turning left...")
            twist.linear.x = 0.0
            twist.angular.z = 0.8

        else:
            twist.linear.x = 0.3  
            twist.angular.z = 0.0 #hier kan dan dus de normale actie van de robot komen 

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidance()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
