"""Benewake single-point LiDARs over UART: TF-Luna, TFmini / TFmini-S / TFmini Plus, TF02-Pro, TF03.

Publishes sensor_msgs/Range (+inf when there is no target, REP 117), the signal strength and,
where the sensor reports it, its temperature. Sets the sensor's frame rate at start and filters
readings by signal strength. See benewake.py.
"""
import math

from sensor_msgs.msg import Range
from std_msgs.msg import Float32, Int32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.run import run_node
from xpi_commons.sensor_node import SensorNode
from xpi_sensors import benewake
from xpi_commons.serial_port import ReconnectingSerial


class TFSerialNode(SensorNode):
    def __init__(self, name='tf_lidar_node', default_model='tf02_pro', default_frame='tf_lidar_link'):
        super().__init__(name)

        self.declare_parameter('port', '/dev/ttyS0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('publish_rate', 20.0)       # Hz: median of the frames in between
        self.declare_parameter('model', default_model)     # tf_luna, tfmini, tfmini_plus, tf02_pro, tf03
        self.declare_parameter('frame_rate', 100.0)        # Hz, sensor output; 0 = leave as set
        self.declare_parameter('min_strength', 100)        # below: no target (+inf)
        self.declare_parameter('frame_id', default_frame)
        self.declare_parameter('mock_hardware', False)

        self.rate = float(self.get_parameter('publish_rate').value)
        if self.rate <= 0:
            raise ValueError('publish_rate must be > 0')
        model = self.get_parameter('model').value
        benewake.model_info(model)                         # ValueError for an unknown model
        frame_rate = float(self.get_parameter('frame_rate').value)
        if frame_rate < 0:
            raise ValueError('frame_rate must be >= 0')
        min_strength = int(self.get_parameter('min_strength').value)
        self.frame_id = self.get_parameter('frame_id').value
        port = self.get_parameter('port').value
        baud = int(self.get_parameter('baudrate').value)
        self.mock_mode = bool(self.get_parameter('mock_hardware').value)
        try:
            if self.mock_mode:
                self.ser = benewake.SimulatedPort()
            else:
                # reopens the port after a USB adapter is unplugged; the frame rate is set again
                self.ser = ReconnectingSerial(port, baud, timeout=0, logger=self.get_logger(),
                                              on_reconnect=lambda _port: self._apply_frame_rate(frame_rate))
            self.reader = benewake.RangeReader(self.ser, model, min_strength)
            confirmed = None
            if frame_rate:
                frame_rate, confirmed = self.reader.set_frame_rate(frame_rate)
        except Exception as e:  # noqa: BLE001 - no pyserial, no port
            hardware_unavailable(self, f'Benewake {model} on {port}', e)
        r = self.reader
        if confirmed is False:
            self.get_logger().warning(f'{r.model}: the sensor did not confirm the {frame_rate:g} Hz frame rate '
                                      '(wrong baud rate, or an older firmware)')
        if frame_rate and frame_rate < self.rate:
            self.get_logger().warning(f'publish_rate {self.rate:g} Hz is above the frame rate {frame_rate:g} Hz')

        self.range_pub = self.create_publisher(Range, '~/range', 10)
        self.strength_pub = self.create_publisher(Int32, '~/strength', 10)
        self.temp_pub = self.create_publisher(Float32, '~/temp', 10) if r.has_temp else None
        self.timer = self.create_timer(1.0 / self.rate, self.timer_callback)
        self.get_logger().info(f'{r.model} on {port}: max {r.max_range:g} m, frame rate '
                               f'{frame_rate:g} Hz, strength >= {min_strength}{" (MOCK)" if self.mock_mode else ""}')

    def _apply_frame_rate(self, rate):
        if rate:
            self.reader.set_frame_rate(rate)

    def timer_callback(self):
        try:
            reading = self.reader.read()
        except OSError as e:
            self.get_logger().warning(f'LiDAR read failed: {e}', throttle_duration_sec=10.0)
            return
        if reading is None:
            return
        dist, strength, temp = reading
        r = self.reader
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = math.radians(r.fov_deg)
        msg.min_range, msg.max_range = r.min_range, r.max_range
        msg.range = float(dist)
        self.range_pub.publish(msg)
        self.strength_pub.publish(Int32(data=int(strength)))
        if self.temp_pub is not None and math.isfinite(temp):
            self.temp_pub.publish(Float32(data=float(temp)))

    def destroy_node(self):
        ser = getattr(self, 'ser', None)
        if ser is not None:
            ser.close()
        super().destroy_node()


def main(args=None, name='tf_lidar_node', default_model='tf02_pro', default_frame='tf_lidar_link'):
    return run_node(TFSerialNode, args, node_kwargs={
        'name': name, 'default_model': default_model, 'default_frame': default_frame})


def main_tfmini_plus(args=None):
    """``tfmini_plus_node``: the same node with the TFmini Plus as default model."""
    return main(args, 'tfmini_plus_node', 'tfmini_plus', 'tfmini_plus_link')


if __name__ == '__main__':
    main()
