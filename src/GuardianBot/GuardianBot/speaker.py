import os
import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ament_index_python.packages import get_package_share_directory

class Speaker(Node):
    def __init__(self):
        super().__init__("speaker")
        package_share_directory = get_package_share_directory('GuardianBot')
        
        self.audio_dir = os.path.join(package_share_directory, 'audio_cmd')
        
        self.get_logger().info(f"Audio directory resolved to: {self.audio_dir}")

        self.audio_files = {
            "warn": "please_keep_quiet.wav",
            "guide": "follow_me.wav",
            "ask": "ask_move_or_keep_quiet.wav",
            "arrived": "arrived.wav"    
        }

        self.subscription = self.create_subscription(
            String,
            "/guardianbot/audio_cmd",
            self.callback,
            10,
        )

        self.get_logger().info("Speaker node started. Waiting for audio commands...")

    def callback(self, msg: String):
        cmd = msg.data.strip()
        self.get_logger().info(f"Received audio command: '{cmd}'")

        if cmd not in self.audio_files:
            self.get_logger().warn(f"Unknown audio command: {cmd}")
            return

        filename = self.audio_files[cmd]
        # Use self.audio_dir to resolve path
        audio_path = os.path.join(self.audio_dir, filename)

        if not os.path.exists(audio_path):
            self.get_logger().error(f"Audio file not found: {audio_path}")
            return

        try:
            # Attempt to play audio using aplay
            subprocess.Popen(["aplay", audio_path])
            self.get_logger().info(f"Executing playback command: {audio_path}")
            
        except FileNotFoundError:
            self.get_logger().warn("[Test Mode] 'aplay' command not found, skipping playback.")
            
        except Exception as e:
            self.get_logger().warn(f"[Test Mode] Error executing playback command (ignoring): {e}")


def main(args=None):
    rclpy.init(args=args)
    node = Speaker()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()