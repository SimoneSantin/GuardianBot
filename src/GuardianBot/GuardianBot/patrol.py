import rclpy
from rclpy.node import Node
from enum import IntEnum
from threading import Lock, Thread
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Directions,TurtleBot4Navigator
from std_msgs.msg import Float32
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import time




class SoundMonitor(Node):     # this class will run in the background and monitor noise

    def __init__(self, lock):
        super().__init__('sound_monitor')

        self.lock = lock
        self.angle = 0.0
        self.get_logger().info("SoundMonitor node created")

        

        # Subscribe to the /sound_direction topic with explicit QoS
        self.sub = self.create_subscription(
            Float32,
            '/sound_direction',
            self.sound_state_callback,
            10
        )

        self.sub = self.create_subscription(
            Float32,
            '/patrol_state',
            self.patrol_state_callback,
            10
        )

        self.state_pub = self.create_publisher(
            Float32,
            "/patrol_state",
            10
        )

    # Callbacks
    def sound_state_callback(self, msg: Float32):
        with self.lock:
            try:
                self.angle = float(msg.data)
                self.get_logger().debug(f"Received sound direction: {self.angle}")
            except Exception as e:
                self.get_logger().error(f"Error parsing message: {e}")

    def patrol_state_callback(self, msg: Float32):
        with self.lock:
            try:
                self.state = float(msg.data)
                self.get_logger().debug(f"New state: {self.state}")
            except Exception as e:
                self.get_logger().error(f"Error parsing message: {e}")

    def thread_function(self):
        self.get_logger().info("SoundMonitor thread starting executor.spin()")
        executor = SingleThreadedExecutor()
        executor.add_node(self)
        executor.spin()
        self.get_logger().info("SoundMonitor executor.spin() exited")







def main():
    rclpy.init()

    lock = Lock()
    sound_monitor = SoundMonitor(lock)
    thread = Thread(target=sound_monitor.thread_function, daemon=True)
    thread.start()

    # short wait so the executor registers the subscription
  
    time.sleep(0.2)


    patrol = True
    position_index = 0
    angle  = 0
    previous_angle = 0
    state = 0

    print("start nav")
    navigator = TurtleBot4Navigator()
    navigator.info("Setting Pose")

    # Wait for Nav2
    navigator.waitUntilNav2Active()

    navigator.info("Setting Pose")
    # Set initial pose
    initial_pose = navigator.getPoseStamped([0.0, 0.0],TurtleBot4Directions.EAST,)
    navigator.info("Setting Pose2")
    navigator.setInitialPose(initial_pose)

    # Set goal poses
    goal_poses = []
    navigator.info("making poses")
    
    goal_poses.append(navigator.getPoseStamped([-2.0, 0.0],TurtleBot4Directions.EAST))
    goal_poses.append(navigator.getPoseStamped([-2.0, -2.0],TurtleBot4Directions.NORTH))
    goal_poses.append(navigator.getPoseStamped([0.0, -2.0],TurtleBot4Directions.WEST))
    goal_poses.append(navigator.getPoseStamped([0.0, 0.0],TurtleBot4Directions.SOUTH))
    
   


    navigator.info("entering loop")
    while True :
        if angle != previous_angle:
            patrol = False
            msg = Float32()
            msg.data = 1
            sound_monitor.state_pub.publish(msg)
        else:
            previous_angle = angle
            print(angle)
        

        

        if state == 0:
            # Navigate to next position
            navigator.info(str(position_index))
            navigator.startToPose(goal_poses[position_index])

            position_index = position_index + 1
            if position_index >= len(goal_poses):
                position_index = 0
        elif state == 2:
            #speaker
            msg = Float32()
            msg.data = 4
            sound_monitor.state_pub.publish(msg)
        elif state == 5:
            navigator.startToPose(navigator.getPoseStamped([0.45, -3.15],TurtleBot4Directions.EAST))
        else:
            navigator.info(str(position_index))
            


    rclpy.shutdown()


if __name__ == "__main__":
   main()

