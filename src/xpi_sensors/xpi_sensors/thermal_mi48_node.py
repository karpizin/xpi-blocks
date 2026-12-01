"""Waveshare 80x62 thermal camera (Meridian MI48 + SenXor): Thermal Camera HAT, Thermal-90 Camera
HAT and the Thermal-44/90 Camera Modules. I2C for setup, SPI for frames, DATA_READY on a GPIO.

Publishes a 32FC1 image in degC, the hottest and coldest pixel and the hot spot position.
The USB versions of the camera use a different protocol and are not covered.
"""
import array
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Image, Temperature

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_sensors import mi48


class _SimulatedCamera:
    """mock_hardware: a 22 degC room with a person-warm blob drifting across the view."""
    def __init__(self, fps):
        self.period, self.next = 1.0 / fps, time.monotonic()
        self.counter = 0

    def read_frame(self, check_crc=True):
        now = time.monotonic()
        if now < self.next:
            return None
        self.next = now + self.period
        self.counter += 1
        cx = 40 + 25 * math.sin(now / 5.0)
        cy = 31 + 10 * math.cos(now / 7.0)
        pixels = [22.0 + 12.0 * math.exp(-((x - cx) ** 2 + (y - cy) ** 2) / 40.0)
                  for y in range(mi48.HEIGHT) for x in range(mi48.WIDTH)]
        return ({'counter': self.counter, 'die_temp': 30.0, 'max': max(pixels),
                 'min': min(pixels)}, pixels)

    def stop(self):
        pass


class ThermalMI48Node(SensorNode):
    def __init__(self):
        super().__init__('thermal_mi48_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', mi48.ADDRESS)   # 0x40, or 0x41
        self.declare_parameter('spi_bus', 0)
        self.declare_parameter('spi_device', 1)               # HAT: SS on GPIO 7 = CE1
        self.declare_parameter('spi_speed_hz', 15000000)
        self.declare_parameter('cs_gpio', -1)                 # >= 0: drive SS as a GPIO (Pi 5 spi0-0cs)
        self.declare_parameter('data_ready_gpio', 24)         # -1: poll the STATUS register
        self.declare_parameter('reset_gpio', 23)              # -1: no hardware reset at start
        self.declare_parameter('fps', 12.5)                   # up to 25
        self.declare_parameter('emissivity', 0.95)
        self.declare_parameter('offset', 0.0)                 # K added to every pixel (+-6.35)
        self.declare_parameter('temporal_filter', False)
        self.declare_parameter('median_filter', False)
        self.declare_parameter('check_crc', True)
        self.declare_parameter('frame_id', 'thermal_camera_link')
        self.declare_parameter('mock_hardware', False)

        fps = float(self.get_parameter('fps').value)
        mi48.divider_for(fps)                                  # ValueError for a bad rate
        mi48.offset_code(float(self.get_parameter('offset').value))
        self.frame_id = self.get_parameter('frame_id').value
        self.check_crc = bool(self.get_parameter('check_crc').value)
        mock = bool(self.get_parameter('mock_hardware').value)
        bus_id = self.get_parameter('i2c_bus').value
        address = int(self.get_parameter('i2c_address').value)
        self.spi = None
        self.gpio = []
        if mock:
            self.camera = _SimulatedCamera(fps)
            info = {'type': 0, 'firmware': 'mock'}
        else:
            try:
                self.camera, info = self._open_camera(bus_id, address, fps)
            except ValueError:
                raise
            except Exception as e:  # noqa: BLE001 - no bus, no spidev, no GPIO, camera error
                self._close()
                hardware_unavailable(self, f'MI48 thermal camera at 0x{address:02X} on I2C bus '
                                           f'{bus_id}', e)

        self.image_pub = self.create_publisher(Image, '~/image', 10)
        self.max_pub = self.create_publisher(Temperature, '~/max_temperature', 10)
        self.min_pub = self.create_publisher(Temperature, '~/min_temperature', 10)
        self.hot_pub = self.create_publisher(PointStamped, '~/hotspot', 10)
        self.bad_frames = 0
        # poll a bit faster than the frame rate; DATA_READY says when a frame is there
        self.create_timer(1.0 / min(100.0, 3.0 * fps), self.timer_callback)
        self.get_logger().info(f'MI48 thermal camera (type {info["type"]}, firmware '
                               f'{info["firmware"]}) at {fps} fps{" (MOCK)" if mock else ""}')

    def _open_camera(self, bus_id, address, fps):
        import spidev
        from gpiozero import DigitalInputDevice, DigitalOutputDevice

        reset_pin = int(self.get_parameter('reset_gpio').value)
        if reset_pin >= 0:
            reset = DigitalOutputDevice(reset_pin, initial_value=True)
            self.gpio.append(reset)
            reset.off()
            time.sleep(0.001)                                 # nRESET low for >= 32 us
            reset.on()
            time.sleep(0.5)
        ready = None
        ready_pin = int(self.get_parameter('data_ready_gpio').value)
        if ready_pin >= 0:
            dev = DigitalInputDevice(ready_pin, pull_up=None, active_state=True)
            self.gpio.append(dev)
            ready = lambda: dev.value       # noqa: E731
        cs = None
        cs_pin = int(self.get_parameter('cs_gpio').value)
        if cs_pin >= 0:
            cs = DigitalOutputDevice(cs_pin, initial_value=True)
            self.gpio.append(cs)
        self.spi = spidev.SpiDev()
        self.spi.open(int(self.get_parameter('spi_bus').value),
                      int(self.get_parameter('spi_device').value))
        self.spi.mode = 0
        self.spi.max_speed_hz = int(self.get_parameter('spi_speed_hz').value)
        if cs is not None:
            self.spi.no_cs = True
        camera = mi48.MI48(get_smbus(bus_id), self.spi, address, data_ready=ready, cs=cs)
        camera.wait_boot()
        camera.check_status()
        info = camera.info()
        camera.configure(fps=fps, emissivity=float(self.get_parameter('emissivity').value),
                         offset=float(self.get_parameter('offset').value),
                         temporal_filter=bool(self.get_parameter('temporal_filter').value),
                         median_filter=bool(self.get_parameter('median_filter').value))
        camera.start()
        return camera, info

    def timer_callback(self):
        try:
            frame = self.camera.read_frame(self.check_crc)
        except ValueError as e:              # CRC mismatch: drop the frame
            self.bad_frames += 1
            self.get_logger().warning(f'thermal frame dropped: {e} ({self.bad_frames} so far)',
                                      throttle_duration_sec=10.0)
            return
        except OSError as e:
            self.get_logger().warning(f'thermal camera read failed: {e}', throttle_duration_sec=5.0)
            return
        if frame is None:
            return
        _header, pixels = frame
        self.publish(pixels)

    def publish(self, pixels):
        stamp = self.get_clock().now().to_msg()
        img = Image()
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        img.height, img.width = mi48.HEIGHT, mi48.WIDTH
        img.encoding = '32FC1'
        img.is_bigendian = 0
        img.step = 4 * mi48.WIDTH
        img.data = array.array('f', pixels).tobytes()
        self.image_pub.publish(img)

        hot = max(range(len(pixels)), key=pixels.__getitem__)
        for pub, value in ((self.max_pub, pixels[hot]), (self.min_pub, min(pixels))):
            t = Temperature()
            t.header.stamp, t.header.frame_id = stamp, self.frame_id
            t.temperature = float(value)
            pub.publish(t)
        p = PointStamped()
        p.header.stamp, p.header.frame_id = stamp, self.frame_id
        p.point.x, p.point.y = float(hot % mi48.WIDTH), float(hot // mi48.WIDTH)
        p.point.z = float(pixels[hot])
        self.hot_pub.publish(p)

    def _close(self):
        if self.spi is not None:
            try:
                self.spi.close()
            except OSError:
                pass
            self.spi = None
        for dev in self.gpio:
            dev.close()
        self.gpio = []

    def destroy_node(self):
        camera = getattr(self, 'camera', None)
        if camera is not None:
            try:
                camera.stop()
            except OSError:
                pass
        self._close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ThermalMI48Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
