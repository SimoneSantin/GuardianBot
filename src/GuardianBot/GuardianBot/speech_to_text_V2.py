#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, Float32, String
import speech_recognition as sr
import numpy as np
import array
import re
import time

from rclpy.qos import qos_profile_sensor_data

# Audio Config (Must match the publisher)
RATE = 16000
SAMPLE_WIDTH = 2  # 2 bytes for Int16

class SpeechRecNode(Node):
    def __init__(self):
        super().__init__('speech_recognition_node')
        
        self.subscription = self.create_subscription(
            Int16MultiArray,
            '/audio_stream',
            self.audio_callback,
            qos_profile=qos_profile_sensor_data,
            
        )
        self.subscription = self.create_subscription(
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
        self.audio_pub = self.create_publisher(
            String,
            "/guardianbot/audio_cmd",
            10
        )
        self.previous_state = 0
        self.recognizer = sr.Recognizer()
        self.listen = False
        # Buffer to hold audio bytes until we have enough to process
        self.audio_buffer = bytearray()
        
        # How many seconds of audio to process at a time (simplified approach)
        self.process_interval_seconds = 5
        self.bytes_per_process = RATE * SAMPLE_WIDTH * self.process_interval_seconds
        
        self.get_logger().info("Speech Recognition Node Started")

    def audio_callback(self, msg):
        # 1. Convert ROS Int16MultiArray back to bytes
        # efficient conversion using python array
        raw_data = array.array('h', msg.data).tobytes()
        
        # 2. Add to buffer when listening is needed
        if self.listen:
            self.audio_buffer.extend(raw_data)
        
        # 3. Check if we have enough data to attempt recognition
        if len(self.audio_buffer) >= self.bytes_per_process:
            self.process_speech(self.audio_buffer)
            # Clear buffer (or implement a sliding window for better results)
            self.audio_buffer = bytearray()
            self.listen = False

    def process_speech(self, audio_bytes):
        # Convert raw bytes to AudioData object expected by speech_recognition
        audio_data = sr.AudioData(bytes(audio_bytes), RATE, SAMPLE_WIDTH)
        
        try:
            self.get_logger().info("Processing speech...")
            # Using Google Web Speech API (requires internet, easy to set up)
            # For offline, you can use Sphinx or Whisper
            text = self.recognizer.recognize_google(audio_data)
            self.get_logger().info(f"I heard: '{text}'")                
            
            #decision tree for speech recognition
            if "yes" in text:
                self.get_logger().info(f"heard yes")

                #play audio
                msg = String()
                msg.data = "guide"
                self.audio_pub.publish(msg)
                time.sleep(8)

                msg = Float32()
                msg.data = 5.0
                self.state_pub.publish(msg)
            elif "no" in text:
                self.get_logger().info(f"heard no")

                msg = String()
                msg.data = "warn"
                self.audio_pub.publish(msg)
                time.sleep(8)

                msg = Float32()
                msg.data = 0.0
                self.state_pub.publish(msg)
            else:
                self.get_logger().info(f"heard nothing")

        except sr.UnknownValueError:
            self.get_logger().warn("Could not understand audio")
            self.listen = True
            self.get_logger().info(f"start listening again")
        except sr.RequestError as e:
            self.get_logger().error(f"API Error: {e}")

    def patrol_state_callback(self, msg: Float32):
        #only start when comming from driving towards someone and after having seen someone then play first audio and start listening
        if self.previous_state == 1 and float(msg.data) == 2:
            self.previous_state = float(msg.data)
            msg2 = String()
            msg2.data = "ask"
            self.audio_pub.publish(msg2)
            time.sleep(7)
            self.listen = True
            self.get_logger().info(f"start listening")
        
        self.previous_state = float(msg.data)





def main(args=None):
    rclpy.init(args=args)
    node = SpeechRecNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
