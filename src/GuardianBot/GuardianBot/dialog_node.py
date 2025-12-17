import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
import speech_recognition as sr

class DialogNode(Node):
    def __init__(self):
        super().__init__("dialog_node")

        self.trigger_sub = self.create_subscription(
            Bool,
            "/guardianbot/start_dialog",
            self.trigger_callback,
            10,
        )

        self.audio_cmd_pub = self.create_publisher(
            String,
            "/guardianbot/audio_cmd",
            10,
        )

        self.recognizer = sr.Recognizer()
    
        self.microphone = None 
        self.use_mic = True # Default to trying the mic

        self.busy = False
        self.get_logger().info("DialogNode started. Microphone will be initialized on demand.")

    def trigger_callback(self, msg: Bool):
        if not msg.data:
            return
        if self.busy:
            return
        self.busy = True
        self.get_logger().info("Start dialog triggered.")
        try:
            self.run_dialog()
        finally:
            self.busy = False

    def run_dialog(self):
        #  Ask the question
        ask_msg = String()
        ask_msg.data = "ask"
        self.audio_cmd_pub.publish(ask_msg)
        self.get_logger().info("Published 'ask' command.")
        
        time.sleep(10) 

        text = ""

        # Get input (Voice or Keyboard)
        if self.use_mic:
            try:
                # Initialize mic only when needed to prevent Audio Device Busy errors.
                self.get_logger().info("Initializing microphone...")
                with sr.Microphone(device_index=1) as source:
                    self.get_logger().info("Listening for yes/no... (Please speak)")
                    
                    # Adjust for ambient noise (requires mic access)
                    self.recognizer.adjust_for_ambient_noise(source, duration=1)
                    
                    audio = self.recognizer.listen(
                        source,
                        timeout=7,
                        phrase_time_limit=5,
                    )
                
                # Audio captured, resource released. Now recognizing...
                text = self.recognizer.recognize_google(audio, language="en-US")
                self.get_logger().info(f"Recognized: {text}")

            except OSError:
                # If mic is not found or busy
                self.get_logger().warn("Microphone init failed. Switching to Keyboard mode.")
                self.use_mic = False 
            except sr.WaitTimeoutError:
                self.get_logger().warn("Listening timed out (no speech detected).")
                return
            except sr.UnknownValueError:
                self.get_logger().warn("Could not understand audio.")
                return
            except Exception as e:
                self.get_logger().error(f"Error during recording: {e}")
                return

        # Fallback to keyboard if mic failed or is disabled
        if not self.use_mic or text == "": 
            print("\n" + "="*40)
            print("[Simulation] Simulating voice input.")
            print("Please type 'yes' or 'no' and press Enter:")
            text = input(">> ")
            print("="*40 + "\n")

        # Process logic
        text = text.strip().lower()
        cmd = "warn" # Default action

        if "yes" in text:
            cmd = "guide"
        elif "no" in text:
            cmd = "warn"
        else:
            self.get_logger().warn(f"Unclear answer ({text}), defaulting to warn.")

        # Publish result
        cmd_msg = String()
        cmd_msg.data = cmd
        self.audio_cmd_pub.publish(cmd_msg)
        self.get_logger().info(f"Published command: {cmd}")


def main(args=None):
    rclpy.init(args=args)
    node = DialogNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()