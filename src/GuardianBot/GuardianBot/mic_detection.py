#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import usb.core
import usb.util
import time
from GuardianBot.tuning import Tuning  

#Microphone node for publishing the angle after normalization
class MicrophoneNode(Node):

    def __init__(self):
        super().__init__('microphone_node')
        self.get_logger().info("MicrophoneNode started")

        # Topic output for navigation
        self.pub = self.create_publisher(
            Float32,
            '/sound_direction',
            10
        )

        # Init USB device
        dev = usb.core.find(idVendor=0x2886, idProduct=0x0018)
        if dev is None:
            self.get_logger().error("ReSpeaker not found!")
            exit(1)

        self.mic = Tuning(dev)

        self.timer = self.create_timer(0.05, self.read_mic)

        Tuning.set_vad_threshold(3.5) #SET THE THRESHOLD WITH THIS FUNCTION

    def read_mic(self):
        raw_angle = self.mic.direction

        if raw_angle is None:
            return

        # normalize the angle: 0–360 → -180/+180
        angle = raw_angle
        if angle > 180:
            angle -= 360

        msg = Float32()
        msg.data = float(angle)
        self.pub.publish(msg)

        self.get_logger().info(f"Mic angle raw={raw_angle}, normalized={angle}")


def main(args=None):
    rclpy.init(args=args)
    node = MicrophoneNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
