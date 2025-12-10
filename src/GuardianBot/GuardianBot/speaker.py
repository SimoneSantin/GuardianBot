import os
import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
# 引入ROS 2查找包路径的工具
from ament_index_python.packages import get_package_share_directory

class Speaker(Node):
    def __init__(self):
        super().__init__("speaker")

        # --- 核心修改开始 ---
        # 自动找到安装后的 share/GuardianBot 目录
        package_share_directory = get_package_share_directory('GuardianBot')
        
        # 拼接出 audio_cmd 的完整路径
        self.audio_dir = os.path.join(package_share_directory, 'audio_cmd')
        
        self.get_logger().info(f"Audio directory resolved to: {self.audio_dir}")
        # --- 核心修改结束 ---

        self.audio_files = {
            "warn": "please_keep_quiet.wav",
            "guide": "follow_me.wav",
            "ask": "ask_move_or_keep_quiet.wav",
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
        # 使用 self.audio_dir
        audio_path = os.path.join(self.audio_dir, filename)

        if not os.path.exists(audio_path):
            self.get_logger().error(f"Audio file not found: {audio_path}")
            return

# --- 换成这段新代码 ---
        try:
            subprocess.Popen(["aplay", audio_path])
            self.get_logger().info(f"正在执行播放指令: {audio_path}")
            
        except FileNotFoundError:
            # 这种情况是为了防止你的电脑上连 'aplay' 这个软件都没装
            self.get_logger().warn("【测试模式】未找到 'aplay' 命令，跳过播放。")
            
        except Exception as e:
            # 这里捕获其他所有奇怪的错误，保证节点不死
            self.get_logger().warn(f"【测试模式】播放命令发出时出错 (忽略此错误): {e}")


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