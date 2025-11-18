import numpy as np
import sounddevice as sd
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool

SAMPLE_RATE = 16000
FRAME_MS = 50
THRESHOLD = 0.02
SMOOTH_WIN = 8
PUBLISH_HZ = 20.0


class NoiseCore:
    def __init__(self, threshold=THRESHOLD, smooth_win=SMOOTH_WIN):
        self.th = threshold
        self.buf = deque(maxlen=smooth_win)
        self.smooth = 0.0
        self.is_loud = False

    def process(self, frame: np.ndarray):
        rms = float(np.sqrt(np.mean(frame**2)))
        self.buf.append(rms)
        self.smooth = float(np.mean(self.buf))
        self.is_loud = self.smooth > self.th
        return rms, self.smooth, self.is_loud


class NoiseMonitor(Node):
    def __init__(self):
        super().__init__('noise_monitor')

        self.declare_parameter('threshold', THRESHOLD)
        self.declare_parameter('frame_ms', FRAME_MS)
        self.declare_parameter('smooth_win', SMOOTH_WIN)
        self.declare_parameter('device_index', -1)
        self.declare_parameter('publish_hz', PUBLISH_HZ)

        threshold = float(self.get_parameter('threshold').value)
        frame_ms = int(self.get_parameter('frame_ms').value)
        smooth_win = int(self.get_parameter('smooth_win').value)
        device = int(self.get_parameter('device_index').value)
        publish_hz = float(self.get_parameter('publish_hz').value)

        self.core = NoiseCore(threshold=threshold, smooth_win=smooth_win)
        frame_size = int(SAMPLE_RATE * frame_ms / 1000)

        self.pub_vol = self.create_publisher(Float32, '/noise/volume', 10)
        self.pub_loud = self.create_publisher(Bool, '/noise/is_loud', 10)
        self.timer = self.create_timer(1.0 / publish_hz, self.on_timer)
        self.latest = None

        try:
            self.stream = sd.InputStream(
                device=None if device < 0 else device,
                samplerate=SAMPLE_RATE,
                channels=1,
                blocksize=frame_size,
                dtype='float32',
                callback=self.on_audio
            )
            self.stream.start()
            self.get_logger().info(
                f'Audio stream started (device={device}, frame_ms={frame_ms}, threshold={threshold})'
            )
        except Exception as e:
            self.get_logger().error(
                f'Failed to start audio stream: {e}'
            )
            raise

    def on_audio(self, indata, frames, time, status):
        if status:
            self.get_logger().warn(f'Audio status: {status}')
        self.latest = self.core.process(indata)

    def on_timer(self):
        if self.latest is None:
            return
        _, smooth, loud = self.latest
        self.pub_vol.publish(Float32(data=float(smooth)))
        self.pub_loud.publish(Bool(data=bool(loud)))


def main(args=None):
    rclpy.init(args=args)
    node = NoiseMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
