"""Melexis MLX90640 thermal camera, 32x24 pixels (I2C 0x33): Adafruit 4407 / 4469, Pimoroni,
Waveshare and generic breakouts, 55 or 110 deg field of view.

Same outputs as the MI48 node: a 32FC1 image in degC, ``~/max_temperature``,
``~/min_temperature`` and ``~/hotspot``.

The calibration maths (Melexis' algorithm, 768 pixels) comes from adafruit-circuitpython-mlx90640
and runs in pure Python, so a Pi 4/5 manages about 1-2 complete frames per second; the reads
run in a thread and never block the node. Each frame is two subpages (chess pattern), so a
moving object can show a checkerboard at low rates.
"""
import math
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_sensors.thermal_image import ThermalPublisher

WIDTH, HEIGHT = 32, 24
ADDRESS = 0x33
# subpage rates of the chip (control register 0x800D bits 7..9); a full frame takes two
REFRESH_RATES = {0.5: 0, 1.0: 1, 2.0: 2, 4.0: 3, 8.0: 4, 16.0: 5, 32.0: 6, 64.0: 7}
OPENAIR_TA_SHIFT = 8.0          # Melexis: reflected temperature = sensor Ta - 8 degC in open air


def read_frame(sensor, emissivity, out):
    """Both subpages into ``out`` (768 degC values), with the given emissivity.

    The library's getFrame() fixes emissivity at 0.95; the same steps with ours."""
    frame = [0] * 834
    for _ in range(2):
        sensor._GetFrameData(frame)
        tr = sensor._GetTa(frame) - OPENAIR_TA_SHIFT
        sensor._CalculateTo(frame, emissivity, tr, out)


def orient(pixels, flip_horizontal, flip_vertical):
    rows = [pixels[r * WIDTH:(r + 1) * WIDTH] for r in range(HEIGHT)]
    if flip_horizontal:
        rows = [row[::-1] for row in rows]
    if flip_vertical:
        rows = rows[::-1]
    return [v for row in rows for v in row]


class _SimulatedMLX90640:
    """mock_hardware: a 21 degC room with a 34 degC blob drifting across the view."""

    def getFrame(self, out):                       # noqa: N802 - the library's name
        time.sleep(0.25)
        now = time.monotonic()
        cx, cy = 16 + 10 * math.sin(now / 5.0), 12 + 5 * math.cos(now / 7.0)
        for i in range(WIDTH * HEIGHT):
            x, y = i % WIDTH, i // WIDTH
            out[i] = 21.0 + 13.0 * math.exp(-((x - cx) ** 2 + (y - cy) ** 2) / 12.0)


class ThermalMLX90640Node(SensorNode):
    def __init__(self):
        super().__init__('thermal_mlx90640_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', ADDRESS)
        self.declare_parameter('refresh_rate', 4.0)       # Hz subpages: 0.5, 1, 2, 4, 8, 16, 32, 64
        self.declare_parameter('emissivity', 0.95)
        self.declare_parameter('flip_horizontal', False)  # mirror image (sensor seen from the back)
        self.declare_parameter('flip_vertical', False)    # mounted upside down
        self.declare_parameter('frame_id', 'thermal_camera_link')
        self.declare_parameter('mock_hardware', False)

        rate = float(self.get_parameter('refresh_rate').value)
        if rate not in REFRESH_RATES:
            raise ValueError(f'refresh_rate must be one of {", ".join(f"{r:g}" for r in REFRESH_RATES)} Hz, '
                             f'not {rate:g}')
        self.emissivity = float(self.get_parameter('emissivity').value)
        if not 0.1 <= self.emissivity <= 1.0:
            raise ValueError(f'emissivity must be 0.1..1.0, got {self.emissivity}')
        self.flip_h = bool(self.get_parameter('flip_horizontal').value)
        self.flip_v = bool(self.get_parameter('flip_vertical').value)
        bus_id = int(self.get_parameter('i2c_bus').value)
        address = int(self.get_parameter('i2c_address').value)
        mock = bool(self.get_parameter('mock_hardware').value)
        if mock:
            self.sensor = _SimulatedMLX90640()
        else:
            try:
                import adafruit_mlx90640

                from xpi_commons.i2c_helper import blinka_i2c
                self.sensor = adafruit_mlx90640.MLX90640(blinka_i2c(bus_id), address)  # reads the EEPROM
                self.sensor.refresh_rate = REFRESH_RATES[rate]
            except Exception as e:  # noqa: BLE001 - library missing, no device
                hardware_unavailable(self, f'MLX90640 at 0x{address:02X} on I2C bus {bus_id}', e)

        self.out = ThermalPublisher(self, self.get_parameter('frame_id').value)
        self.lock = threading.Lock()
        self.latest = None
        self.errors = 0
        self.running = True
        self.expect_data_every(max(10.0, 4.0 / rate))
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()
        self.create_timer(0.1, self.timer_callback)
        self.get_logger().info(f'MLX90640 at 0x{address:02X} on bus {bus_id}, {rate:g} Hz subpages, '
                               f'emissivity {self.emissivity:g}{" (MOCK)" if mock else ""}')

    def _read_loop(self):
        buf = [0.0] * (WIDTH * HEIGHT)
        while self.running:
            try:
                if isinstance(self.sensor, _SimulatedMLX90640):
                    self.sensor.getFrame(buf)
                else:
                    read_frame(self.sensor, self.emissivity, buf)
            except (OSError, RuntimeError, ValueError) as e:   # I2C error, "Too many retries"
                with self.lock:
                    self.errors += 1
                    self.last_error = e
                time.sleep(0.5)
                continue
            frame = list(buf)
            with self.lock:
                self.latest = frame

    def timer_callback(self):
        with self.lock:
            frame, self.latest = self.latest, None
            errors, self.errors = self.errors, 0
        if errors:
            self.get_logger().warning(f'MLX90640 read failed ({errors}x): {self.last_error}',
                                      throttle_duration_sec=10.0)
        if frame is None:
            return
        if any(not math.isfinite(v) for v in frame):
            self.get_logger().warning('MLX90640 frame with invalid pixels dropped',
                                      throttle_duration_sec=10.0)
            return
        self.out.publish(orient(frame, self.flip_h, self.flip_v), WIDTH, HEIGHT)

    def destroy_node(self):
        self.running = False
        reader = getattr(self, 'reader', None)
        if reader is not None:
            reader.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ThermalMLX90640Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
