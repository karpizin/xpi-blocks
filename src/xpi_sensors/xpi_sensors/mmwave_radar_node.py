"""Hi-Link mmWave radar (HLK-LD2450 24 GHz 2D, HLK-LD6004 60 GHz 3D) over UART: people
positions, also still ones, in the dark and through thin non-metallic covers.

Publishes the targets in the ROS convention of the radar's frame (x ahead, y left, z up), the
nearest one, and ``~/stop``: true while a target is closer than ``stop_distance`` inside
``stop_angle``, and also while the radar sends nothing. cmd_vel_mux_node takes ``~/stop`` as a
safety input (``safety_inputs:="['radar:/mmwave_radar/stop:0.5']"``) and holds the robot until
the person steps back.
"""
import math
import time

from geometry_msgs.msg import Point, PointStamped, Pose, PoseArray
from std_msgs.msg import Bool, Float32, Int32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_sensors import hlk_radar
from xpi_commons.run import run_node
from xpi_commons.serial_port import ReconnectingSerial

MODELS = {'ld2450': hlk_radar.LD2450_BAUD, 'ld6004': hlk_radar.LD6004_BAUD}


class _SimulatedRadar:
    """mock_hardware: a person walking towards the radar and back, 0.3 .. 3 m, once per 20 s."""

    def __init__(self, model):
        self.model, self.t0, self.next = model, time.monotonic(), 0.0

    def read(self):
        now = time.monotonic()
        if now < self.next:
            return []
        self.next = now + 0.1
        t = now - self.t0
        d = 1.65 + 1.35 * math.cos(2 * math.pi * t / 20.0)
        return [[hlk_radar.Target(0.3 * math.sin(t / 3.0), d,
                                  0.4 if self.model == 'ld6004' else 0.0)]]

    def close(self):
        pass


class _SerialRadar:
    def __init__(self, port, parser):
        self.port, self.parser = port, parser

    def read(self):
        n = self.port.in_waiting
        return self.parser.feed(self.port.read(n)) if n else []

    def close(self):
        self.port.close()


class MmwaveRadarNode(SensorNode):
    def __init__(self):
        super().__init__('mmwave_radar_node')

        self.declare_parameter('model', 'ld2450')             # ld2450 or ld6004
        self.declare_parameter('serial_port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 0)                  # 0: 256000 (LD2450) / 115200 (LD6004)
        self.declare_parameter('multi_target', True)           # LD2450: track up to 3 targets
        self.declare_parameter('mounting', 'side')             # LD6004: side (wall/robot) or top (ceiling)
        self.declare_parameter('flip_lateral', False)          # radar mounted upside down
        self.declare_parameter('max_range', 6.0)               # m, targets beyond are ignored
        self.declare_parameter('stop_distance', 0.6)           # m, 0 = never stop
        self.declare_parameter('stop_angle', 60.0)             # deg either side of straight ahead
        self.declare_parameter('release_time', 1.0)            # s with nobody close before ~/stop clears
        self.declare_parameter('data_timeout', 1.0)            # s without a frame = radar lost = stop
        self.declare_parameter('frame_id', 'radar_link')
        self.declare_parameter('mock_hardware', False)

        self.model = str(self.get_parameter('model').value).lower()
        if self.model not in MODELS:
            raise ValueError(f"model must be one of {', '.join(MODELS)}, not '{self.model}'")
        self.max_range = float(self.get_parameter('max_range').value)
        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.stop_angle = float(self.get_parameter('stop_angle').value)
        self.release_time = float(self.get_parameter('release_time').value)
        self.data_timeout = float(self.get_parameter('data_timeout').value)
        if self.max_range <= 0 or self.stop_distance < 0 or not 0 < self.stop_angle <= 180:
            raise ValueError('max_range must be > 0, stop_distance >= 0, stop_angle in (0, 180]')
        if self.release_time < 0 or self.data_timeout <= 0:
            raise ValueError('release_time must be >= 0, data_timeout > 0')
        self.flip = -1.0 if self.get_parameter('flip_lateral').value else 1.0
        self.frame_id = self.get_parameter('frame_id').value
        mounting = self.get_parameter('mounting').value
        if mounting not in hlk_radar.LD6004_INSTALL:
            raise ValueError(f"mounting must be 'side' or 'top', not '{mounting}'")

        port_name = self.get_parameter('serial_port').value
        baud = int(self.get_parameter('baudrate').value) or MODELS[self.model]
        mock = bool(self.get_parameter('mock_hardware').value)
        if mock:
            self.radar = _SimulatedRadar(self.model)
        else:
            try:
                # reopens the port after a USB adapter is unplugged; the radar is configured again
                port = ReconnectingSerial(port_name, baud, timeout=0, logger=self.get_logger(),
                                          on_reconnect=lambda p: self._configure(p, mounting))
            except Exception as e:  # noqa: BLE001 - no pyserial, no port, no permission
                hardware_unavailable(self, f'{self.model.upper()} radar on {port_name}', e)
            parser = hlk_radar.LD2450Parser() if self.model == 'ld2450' else hlk_radar.LD6004Parser()
            self.radar = _SerialRadar(port, parser)
            self._configure(port, mounting)

        self.targets_pub = self.create_publisher(PoseArray, '~/targets', 10)
        self.nearest_pub = self.create_publisher(PointStamped, '~/nearest', 10)
        self.distance_pub = self.create_publisher(Float32, '~/distance', 10)
        self.count_pub = self.create_publisher(Int32, '~/target_count', 10)
        self.stop_pub = self.create_publisher(Bool, '~/stop', 10)
        now = time.monotonic()
        self.last_frame = now          # grace period at start before "radar lost"
        self.last_close = None
        self.stopping = None
        self.create_timer(0.02, self.poll)       # read the UART
        self.create_timer(0.1, self.watchdog)    # ~/stop also when no frames arrive
        stop = (f'stop closer than {self.stop_distance} m within ±{self.stop_angle:g}°'
                if self.stop_distance else 'no stop distance')
        self.get_logger().info(f'{self.model.upper()} radar on {port_name if not mock else "MOCK"} '
                               f'at {baud} baud, {stop}')

    def _configure(self, port, mounting):
        if self.model == 'ld2450':
            for cmd in hlk_radar.ld2450_tracking_commands(bool(self.get_parameter('multi_target').value)):
                port.write(cmd)
                time.sleep(0.05)
        else:
            port.write(hlk_radar.ld6004_install_command(mounting))

    # --- data ------------------------------------------------------------------------------
    def poll(self):
        try:
            frames = self.radar.read()
        except OSError as e:
            self.get_logger().error(f'radar read failed: {e}', throttle_duration_sec=5.0)
            return
        for targets in frames:
            self.last_frame = time.monotonic()
            self.publish(targets)

    def to_ros(self, t):
        """Radar axes (x right, y ahead, z up) -> REP-103 (x ahead, y left, z up)."""
        return t.y, -self.flip * t.x, t.z

    def publish(self, targets):
        stamp = self.get_clock().now().to_msg()
        targets = [t for t in targets if 0 < t.distance <= self.max_range]
        poses = PoseArray()
        poses.header.stamp, poses.header.frame_id = stamp, self.frame_id
        for t in targets:
            p = Pose()
            p.position.x, p.position.y, p.position.z = self.to_ros(t)
            p.orientation.w = 1.0
            poses.poses.append(p)
        self.targets_pub.publish(poses)
        self.count_pub.publish(Int32(data=len(targets)))
        nearest = min(targets, key=lambda t: t.distance, default=None)
        self.distance_pub.publish(Float32(data=float(nearest.distance) if nearest else math.inf))
        if nearest is not None:
            msg = PointStamped()
            msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
            x, y, z = self.to_ros(nearest)
            msg.point = Point(x=x, y=y, z=z)
            self.nearest_pub.publish(msg)
        now = time.monotonic()
        if any(self.is_close(t) for t in targets):
            self.last_close = now
        self.update_stop(now)

    def is_close(self, t):
        return (self.stop_distance > 0 and t.distance < self.stop_distance
                and abs(t.bearing) <= self.stop_angle)

    def update_stop(self, now):
        lost = now - self.last_frame > self.data_timeout
        close = self.last_close is not None and now - self.last_close <= self.release_time
        stop = lost or close
        if stop != self.stopping:
            if stop:
                why = 'no data from the radar' if lost else 'a target is too close'
                self.get_logger().warning(f'radar stop: {why}')
            elif self.stopping is not None:
                self.get_logger().info('radar stop released')
            self.stopping = stop
        self.stop_pub.publish(Bool(data=stop))

    def watchdog(self):
        now = time.monotonic()
        if now - self.last_frame > self.data_timeout:
            self.get_logger().error(f'no frame from the radar for {self.data_timeout} s',
                                    throttle_duration_sec=10.0)
            self.update_stop(now)

    def destroy_node(self):
        radar = getattr(self, 'radar', None)
        if radar is not None:
            radar.close()
        super().destroy_node()


def main(args=None):
    return run_node(MmwaveRadarNode, args)


if __name__ == '__main__':
    main()
