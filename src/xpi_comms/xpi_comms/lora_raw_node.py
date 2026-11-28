"""Raw LoRa point-to-point link with an SX1276/77/78 module (RFM95/96/98, Ra-01/Ra-02).

Topics:
  ~/tx        std_msgs/String           text to send (UTF-8, at most 255 bytes)
  ~/tx_bytes  std_msgs/UInt8MultiArray  binary payload to send
  ~/rx        std_msgs/String           received payload as text (invalid UTF-8 replaced)
  ~/rx_bytes  std_msgs/UInt8MultiArray  received payload, unchanged
  ~/rssi      std_msgs/Int32            RSSI of the last packet, dBm
  ~/snr       std_msgs/Float32          SNR of the last packet, dB

One thread owns the radio: it sends queued packets and polls for received ones (woken by
DIO0 when that pin is wired). Both ends must use the same frequency, spreading factor,
bandwidth, coding rate and sync word.
"""
import queue
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32, String, UInt8MultiArray

from xpi_commons.hardware import hardware_unavailable
from xpi_comms.sx127x import MAX_PAYLOAD, Sx127x, time_on_air


def open_spi(bus, cs, speed_hz):
    import spidev  # imported here: only needed with real hardware
    spi = spidev.SpiDev()
    spi.open(bus, cs)
    spi.max_speed_hz = speed_hz
    spi.mode = 0
    return spi


class _MockRadio:
    """mock_hardware: every sent packet comes back as a received one (a loopback peer)."""

    def __init__(self):
        self.crc_errors = 0
        self._echo = queue.Queue()
        self.sf, self.bw, self.cr, self.preamble = 7, 125000, 5, 8

    def configure(self, freq_mhz, sf=7, bw=125000, cr=5, **_kw):
        self.sf, self.bw, self.cr = sf, bw, cr

    def send(self, payload, timeout=None):
        self._echo.put(bytes(payload))
        return time_on_air(len(payload), self.sf, self.bw, self.cr)

    def poll_receive(self):
        try:
            return self._echo.get_nowait(), -60, 9.5
        except queue.Empty:
            return None

    def sleep(self):
        pass


class LoRaRawNode(Node):

    def __init__(self):
        super().__init__('lora_raw_node')
        self.declare_parameter('frequency', 433.0)       # MHz: 433 (SX1278), 868/915 (SX1276)
        self.declare_parameter('spreading_factor', 7)    # 7..12
        self.declare_parameter('bandwidth', 125000)      # Hz
        self.declare_parameter('coding_rate', 5)         # 5..8 = 4/5..4/8
        self.declare_parameter('tx_power', 17)           # dBm, 2..20 (PA_BOOST)
        self.declare_parameter('sync_word', 0x12)        # 0x12 private, 0x34 LoRaWAN
        self.declare_parameter('preamble_length', 8)
        self.declare_parameter('crc', True)
        self.declare_parameter('spi_bus', 0)
        self.declare_parameter('spi_cs', 1)              # CE1
        self.declare_parameter('spi_speed_hz', 1000000)
        self.declare_parameter('dio0_pin', 25)           # -1: not wired, poll instead
        self.declare_parameter('reset_pin', 17)          # -1: not wired
        self.declare_parameter('poll_interval', 0.01)    # s, without DIO0 (or as a fallback)
        self.declare_parameter('mock_hardware', False)
        p = {name: self.get_parameter(name).value for name in (
            'frequency', 'spreading_factor', 'bandwidth', 'coding_rate', 'tx_power', 'sync_word',
            'preamble_length', 'crc', 'spi_bus', 'spi_cs', 'spi_speed_hz', 'dio0_pin', 'reset_pin',
            'poll_interval', 'mock_hardware')}
        self.mock_mode = bool(p['mock_hardware'])
        self._poll = float(p['poll_interval'])
        self._wake = threading.Event()
        self._tx = queue.Queue(maxsize=32)
        self._running = True
        self._devices = []

        settings = dict(sf=int(p['spreading_factor']), bw=int(p['bandwidth']),
                        cr=int(p['coding_rate']), tx_power=int(p['tx_power']),
                        sync_word=int(p['sync_word']), preamble=int(p['preamble_length']),
                        crc=bool(p['crc']))
        if self.mock_mode:
            self.get_logger().warn('LoRa: MOCK mode, sent packets are echoed back as received')
            self.radio = _MockRadio()
            self.radio.configure(float(p['frequency']), **settings)
        else:
            try:
                self.radio = Sx127x(open_spi(int(p['spi_bus']), int(p['spi_cs']), int(p['spi_speed_hz'])),
                                    reset=self._reset_line(int(p['reset_pin'])))
                self.radio.configure(float(p['frequency']), **settings)
                self._attach_dio0(int(p['dio0_pin']))
            except ValueError:
                raise   # bad parameters: not a hardware problem
            except Exception as e:  # noqa: BLE001 - spidev/GPIO/chip errors all mean no radio
                self._close_devices()
                hardware_unavailable(
                    self, f"SX127x on SPI {p['spi_bus']}.{p['spi_cs']}", e)
        self.get_logger().info(
            f"LoRa {p['frequency']} MHz SF{settings['sf']} BW{settings['bw'] // 1000}k "
            f"CR4/{settings['cr']} sync 0x{settings['sync_word']:02X}, {settings['tx_power']} dBm")

        self.rx_pub = self.create_publisher(String, '~/rx', 10)
        self.rx_bytes_pub = self.create_publisher(UInt8MultiArray, '~/rx_bytes', 10)
        self.rssi_pub = self.create_publisher(Int32, '~/rssi', 10)
        self.snr_pub = self.create_publisher(Float32, '~/snr', 10)
        self.create_subscription(String, '~/tx', self.tx_callback, 10)
        self.create_subscription(UInt8MultiArray, '~/tx_bytes', self.tx_bytes_callback, 10)

        self.thread = threading.Thread(target=self._radio_loop, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------------ GPIO
    def _reset_line(self, pin):
        if pin < 0:
            return None
        from gpiozero import DigitalOutputDevice
        dev = DigitalOutputDevice(pin, initial_value=True)
        self._devices.append(dev)
        return lambda level: dev.on() if level else dev.off()

    def _attach_dio0(self, pin):
        if pin < 0:
            return
        from gpiozero import DigitalInputDevice
        dev = DigitalInputDevice(pin, pull_up=False)
        dev.when_activated = self._wake.set
        self._devices.append(dev)

    def _close_devices(self):
        for dev in self._devices:
            dev.close()
        self._devices = []

    # ------------------------------------------------------------------ ROS side
    def tx_callback(self, msg):
        self._queue(msg.data.encode('utf-8'))

    def tx_bytes_callback(self, msg):
        self._queue(bytes(msg.data))

    def _queue(self, payload):
        if not payload or len(payload) > MAX_PAYLOAD:
            self.get_logger().error(f'LoRa: payload must be 1..{MAX_PAYLOAD} bytes, got {len(payload)}; not sent')
            return
        try:
            self._tx.put_nowait(payload)
        except queue.Full:
            self.get_logger().warn('LoRa: TX queue full (sending slower than requested), packet dropped')
            return
        self._wake.set()

    # ------------------------------------------------------------------ radio thread
    def _radio_loop(self):
        last_crc = 0
        while self._running:
            self._wake.wait(self._poll)
            self._wake.clear()
            try:
                while not self._tx.empty():
                    payload = self._tx.get_nowait()
                    air = self.radio.send(payload)
                    self.get_logger().debug(f'LoRa: sent {len(payload)} bytes ({air * 1000:.0f} ms on air)')
                while True:
                    pkt = self.radio.poll_receive()
                    if pkt is None:
                        break
                    self._publish(*pkt)
            except Exception as e:  # noqa: BLE001 - keep the link alive, report the error
                self.get_logger().error(f'LoRa: {e}')
            if self.radio.crc_errors != last_crc:
                self.get_logger().warn(f'LoRa: {self.radio.crc_errors - last_crc} packet(s) with a CRC error dropped')
                last_crc = self.radio.crc_errors

    def _publish(self, data, rssi, snr):
        self.rx_pub.publish(String(data=data.decode('utf-8', errors='replace')))
        self.rx_bytes_pub.publish(UInt8MultiArray(data=list(data)))
        self.rssi_pub.publish(Int32(data=int(rssi)))
        self.snr_pub.publish(Float32(data=float(snr)))

    def destroy_node(self):
        self._running = False
        self._wake.set()
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        try:
            self.radio.sleep()
        except Exception:  # noqa: BLE001 - shutting down anyway
            pass
        self._close_devices()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LoRaRawNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
