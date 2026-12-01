"""Microphone level meter: RMS and dBFS of each audio block.

Topics: ~/rms (std_msgs/Float32, 0..1), ~/db (std_msgs/Float32, dB relative to full scale).
"""
import math
import random

import numpy as np
import rclpy
from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import Float32

from xpi_commons.hardware import hardware_unavailable


class AudioLevelNode(SensorNode):
    def __init__(self):
        super().__init__('audio_level_node')

        self.declare_parameter('device_index', -1)   # -1: the default input device
        self.declare_parameter('sample_rate', 16000)  # Hz (was read but never declared: the node could not start)
        self.declare_parameter('block_size', 1600)    # samples per measurement: 100 ms at 16 kHz
        self.declare_parameter('mock_hardware', False)

        device = self.get_parameter('device_index').value
        if device == -1:
            device = None
        self.fs = int(self.get_parameter('sample_rate').value)
        self.block_size = int(self.get_parameter('block_size').value)
        self.mock_mode = bool(self.get_parameter('mock_hardware').value)
        if self.fs <= 0 or self.block_size <= 0:
            raise ValueError('sample_rate and block_size must be > 0')

        self.db_pub = self.create_publisher(Float32, '~/db', 10)
        self.rms_pub = self.create_publisher(Float32, '~/rms', 10)

        self.stream = None
        if self.mock_mode:
            self.get_logger().warn('Audio level: MOCK mode, publishing simulated levels')
            self.create_timer(self.block_size / self.fs, self._mock_block)
            return
        try:
            import sounddevice as sd   # needs PortAudio: imported only for real audio
            self.stream = sd.InputStream(
                device=device,
                channels=1,
                samplerate=self.fs,
                blocksize=self.block_size,
                callback=self.audio_callback,
            )
            self.stream.start()
        except Exception as e:  # noqa: BLE001 - no PortAudio, no device, bad rate: all "no microphone"
            hardware_unavailable(self, f'audio input {device if device is not None else "(default)"}', e)
        self.get_logger().info(f"Audio stream started on device {device if device is not None else 'default'}")

    def audio_callback(self, indata, frames, time, status):
        if status:
            self.get_logger().warn(str(status))
        self._publish(float(np.sqrt(np.mean(np.square(indata)))))

    def _mock_block(self):
        self._publish(0.05 * (1.0 + 0.5 * math.sin(self.get_clock().now().nanoseconds / 1e9)) * random.uniform(0.9, 1.1))

    def _publish(self, rms):
        self.rms_pub.publish(Float32(data=rms))
        self.db_pub.publish(Float32(data=float(20 * np.log10(max(rms, 1e-6)))))   # 1e-6: no log10(0)

    def destroy_node(self):
        if self.stream is not None:
            self.stream.stop()
            self.stream.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AudioLevelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
