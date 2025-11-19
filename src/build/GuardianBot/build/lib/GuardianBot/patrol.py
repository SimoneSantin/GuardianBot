import rclpy
from rclpy.node import Node
from enum import IntEnum
from threading import Lock, Thread
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Directions,TurtleBot4Navigator
from std_msgs.msg import Float32
from rclpy.executors import SingleThreadedExecutor



class SoundMonitor(Node):     #this class will run in the background and monitor noise

    def __init__(self, lock):
        super().__init__('sound_monitor')

        self.lock = lock

        # Subscribe to the /sound_direction topic
        self.sub = self.create_subscription(
            Float32,
            '/sound_direction',      
            self.sound_state_callback,
            10
        )

    # Callbacks
    def sound_state_callback(self, msg):
        with self.lock:
            self.angle = msg

    def thread_function(self):
        executor = SingleThreadedExecutor()
        executor.add_node(self)
        executor.spin()






def main():
    rclpy.init()



    lock = Lock()
    sound_monitor = SoundMonitor(lock)
    patrol = True
    position_index = 0
    angle = previous_angle = 0

    # We will add our code here
    navigator = TurtleBot4Navigator()
    # Start on dock
   

    #thread = Thread(target=sound_monitor.thread_function, daemon=True)
    #thread.start()


    if not navigator.getDockedStatus():
        navigator.info("Docking before initialising pose")
        navigator.dock()


    # Set initial pose
    initial_pose = navigator.getPoseStamped([0.0, 0.0],TurtleBot4Directions.NORTH,)
    navigator.setInitialPose(initial_pose)


    # Wait for Nav2
    navigator.waitUntilNav2Active()

    # Undock
    navigator.undock()

    # Set goal poses
    goal_poses = []
    goal_poses.append(navigator.getPoseStamped([0, -4],TurtleBot4Directions.EAST))
    goal_poses.append(navigator.getPoseStamped([3, -4],TurtleBot4Directions.NORTH))
    goal_poses.append(navigator.getPoseStamped([3, 5],TurtleBot4Directions.WEST))
    goal_poses.append(navigator.getPoseStamped([0, 5],TurtleBot4Directions.SOUTH))



    while True :
      
        patrol = (previous_angle==angle)

        if patrol:
            # Navigate to next position
            navigator.startToPose(goal_poses[position_index])

            position_index = position_index + 1
            if position_index >= len(goal_poses):
                position_index = 0
        else:
            print("sound")


    rclpy.shutdown()


if __name__ == "__main__":
   main()

