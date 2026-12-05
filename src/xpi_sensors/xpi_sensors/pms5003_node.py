#!/usr/bin/env python3
"""Plantower PMS5003 / PMS7003 particulate matter sensor over UART (9600 8N1).

Frames: 42 4D | length (2) | 13 data words (big endian) | checksum (2, sum of all bytes before).
Words 3..5 are PM1.0 / PM2.5 / PM10 for atmospheric conditions (ug/m3).
Commands: 42 4D | cmd | data high | data low | checksum (2): 0xE4 0/1 = sleep / wake up.

Duty cycle (``measure_interval`` > 0): the laser and fan last about 8000 h, a year of continuous
running. Between measurements the sensor sleeps (fan and laser off); for each measurement it is
woken, given ``warmup_time`` (30 s per the datasheet) for the airflow to settle, read for
``measure_time`` and the average is published once.
"""
import math
import struct
import time

from std_msgs.msg import Bool, Float32, Float32MultiArray

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_commons.run import run_node
from xpi_commons.serial_port import ReconnectingSerial

HEADER = b'\x42\x4d'
FRAME_LEN = 32
CMD_SLEEP = 0xE4


def command(cmd, value):
    body = HEADER + bytes([cmd, (value >> 8) & 0xFF, value & 0xFF])
    return body + struct.pack('>H', sum(body))


def frame(pm1, pm25, pm10):
    """A data frame (used by the simulation and the tests)."""
    words = [28, pm1, pm25, pm10, pm1, pm25, pm10] + [0] * 7
    body = HEADER + struct.pack('>14H', *words)
    return body + struct.pack('>H', sum(body))


class PmsParser:
    """Feed bytes, get (pm1, pm2.5, pm10) tuples of the frames with a valid checksum."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                del self.buf[:max(0, len(self.buf) - 1)]
                return out
            del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                return out
            f = bytes(self.buf[:FRAME_LEN])
            length = (f[2] << 8) | f[3]
            if length != 28 or sum(f[:30]) != ((f[30] << 8) | f[31]):
                self.bad_frames += 1
                del self.buf[:1]                # resync on the next header
                continue
            words = struct.unpack('>13H', f[4:30])
            out.append((float(words[3]), float(words[4]), float(words[5])))
            del self.buf[:FRAME_LEN]


class _SimulatedPort:
    """mock_hardware: answers sleep/wake, sends a frame per second while awake."""

    def __init__(self):
        self.awake, self.next = True, 0.0
        self.closed = False

    @property
    def in_waiting(self):
        return FRAME_LEN if self.awake and time.monotonic() >= self.next else 0

    def read(self, n):
        now = time.monotonic()
        if not self.awake or now < self.next:
            return b''
        self.next = now + 1.0
        return frame(int(5 + 2 * math.sin(now / 5)), int(12 + 5 * math.sin(now / 7)),
                     int(20 + 8 * math.sin(now / 9)))

    def write(self, data):
        if data[2] == CMD_SLEEP:
            self.awake = bool(data[4])
            self.next = time.monotonic() + 1.0

    def close(self):
        self.closed = True


class PMS5003Node(SensorNode):
    def __init__(self):
        super().__init__('pms5003_node')

        self.declare_parameter('serial_port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('polling_rate', 1.0)          # Hz, continuous mode
        self.declare_parameter('measure_interval', 0.0)      # s between measurements; 0 = always on
        self.declare_parameter('warmup_time', 30.0)          # s after waking before readings count
        self.declare_parameter('measure_time', 10.0)         # s of readings averaged per measurement
        self.declare_parameter('mock_hardware', False)

        self.polling_rate = float(self.get_parameter('polling_rate').value)
        self.interval = float(self.get_parameter('measure_interval').value)
        self.warmup = float(self.get_parameter('warmup_time').value)
        self.measure_time = float(self.get_parameter('measure_time').value)
        if self.polling_rate <= 0 or self.interval < 0 or self.warmup < 0 or self.measure_time <= 0:
            raise ValueError('polling_rate and measure_time must be > 0, measure_interval and '
                             'warmup_time >= 0')
        if self.interval and self.interval < self.warmup + self.measure_time + 5:
            raise ValueError(f'measure_interval ({self.interval:g} s) must be at least warmup_time + '
                             f'measure_time + 5 s ({self.warmup + self.measure_time + 5:g} s); '
                             'use 0 for continuous measuring')

        self.pm1_pub = self.create_publisher(Float32, '~/pm1_0', 10)
        self.pm25_pub = self.create_publisher(Float32, '~/pm2_5', 10)
        self.pm10_pub = self.create_publisher(Float32, '~/pm10', 10)
        self.all_pub = self.create_publisher(Float32MultiArray, '~/data', 10)   # [PM1.0, PM2.5, PM10]
        self.sleep_pub = self.create_publisher(Bool, '~/sleeping', 10)

        port_name = self.get_parameter('serial_port').value
        if self.get_parameter('mock_hardware').value:
            self.serial = _SimulatedPort()
        else:
            try:
                # reopens the port after a USB adapter is unplugged
                self.serial = ReconnectingSerial(port_name, int(self.get_parameter('baudrate').value),
                                                 timeout=0, logger=self.get_logger(),
                                                 on_reconnect=lambda _port: self._restore_power_state())
            except Exception as e:  # noqa: BLE001 - no pyserial, no port
                hardware_unavailable(self, f'PMS5003 on {port_name}', e)
        self.parser = PmsParser()
        self.latest = None
        self.samples = []
        self.state = None
        if self.interval:
            self.expect_data_every(self.interval + 60.0)
            self._wake(time.monotonic())             # measure right away, then every interval
            self.create_timer(0.2, self.duty_tick)
        else:
            self._send_wake()                        # an earlier run may have left it asleep
            self.create_timer(1.0 / self.polling_rate, self.timer_callback)
        mode = (f'a measurement every {self.interval:g} s ({self.warmup:g} s warm-up, '
                f'{self.measure_time:g} s averaged), asleep in between' if self.interval else 'continuous')
        self.get_logger().info(f'PMS5003 on {port_name}: {mode}')

    # --- sensor commands ---------------------------------------------------------------------
    def _send_wake(self):
        self.serial.write(command(CMD_SLEEP, 1))

    def _restore_power_state(self):
        """A replugged sensor starts awake: put it back to sleep if the duty cycle is resting."""
        if self.interval and self.state == 'sleep':
            self._send_sleep()
        else:
            self._send_wake()

    def _send_sleep(self):
        self.serial.write(command(CMD_SLEEP, 0))

    def _read_frames(self):
        n = self.serial.in_waiting
        return self.parser.feed(self.serial.read(n)) if n else []

    # --- continuous --------------------------------------------------------------------------
    def timer_callback(self):
        try:
            frames = self._read_frames()
        except OSError as e:
            self.get_logger().warning(f'PMS5003 read failed: {e}', throttle_duration_sec=5.0)
            return
        if frames:
            self._publish(*frames[-1])

    # --- duty cycle --------------------------------------------------------------------------
    def _wake(self, now):
        self._send_wake()
        self.state, self.cycle_start, self.samples = 'warmup', now, []
        self.sleep_pub.publish(Bool(data=False))

    def duty_tick(self):
        now = time.monotonic()
        try:
            frames = self._read_frames()
            if self.state == 'sleep':
                if now - self.cycle_start >= self.interval:
                    self._wake(now)
                return
            if self.state == 'warmup' and now - self.cycle_start >= self.warmup:
                self.state = 'measure'
            if self.state == 'measure':
                self.samples += frames
                if now - self.cycle_start >= self.warmup + self.measure_time:
                    self._finish_measurement()
        except OSError as e:
            self.get_logger().warning(f'PMS5003 read failed: {e}', throttle_duration_sec=5.0)

    def _finish_measurement(self):
        if self.samples:
            avg = [sum(v) / len(self.samples) for v in zip(*self.samples)]
            self._publish(*avg)
        else:
            self.get_logger().warning(f'PMS5003 sent no valid frame in {self.measure_time:g} s of '
                                      'measuring (wiring, or still asleep?)')
        self._send_sleep()
        self.state = 'sleep'
        self.sleep_pub.publish(Bool(data=True))

    def _publish(self, pm1, pm25, pm10):
        self.pm1_pub.publish(Float32(data=float(pm1)))
        self.pm25_pub.publish(Float32(data=float(pm25)))
        self.pm10_pub.publish(Float32(data=float(pm10)))
        self.all_pub.publish(Float32MultiArray(data=[float(pm1), float(pm25), float(pm10)]))

    def destroy_node(self):
        port = getattr(self, 'serial', None)
        if port is not None:
            try:
                if self.interval:
                    self._send_sleep()               # leave it resting between runs
                port.close()
            except Exception:  # noqa: BLE001
                pass
        super().destroy_node()


def main(args=None):
    return run_node(PMS5003Node, args)


if __name__ == '__main__':
    main()
