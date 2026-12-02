#!/usr/bin/env python3
import time

import rclpy
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import blinka_i2c

from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import String, Bool

class _SimulatedPN532:
    """mock_hardware: a tag held to the reader for 3 s every 10 s."""
    firmware_version = (0x32, 1, 6, 7)
    UID = bytearray(b'\x4a\x3c\x1d\x92')

    def __init__(self):
        self.t0 = time.monotonic()

    def SAM_configuration(self):  # noqa: N802 - the library's name
        pass

    def read_passive_target(self, timeout=1.0):
        return self.UID if (time.monotonic() - self.t0) % 10.0 < 3.0 else None


class NFCReaderNode(SensorNode):
    """
    ROS2 Node for PN532 NFC/RFID Reader via I2C.
    Publishes UID of detected tags.
    """
    def __init__(self):
        super().__init__('nfc_reader_node')
        
        # Parameters
        self.declare_parameter('polling_rate', 2.0) # Hz
        # Optional BCM pins wired to the PN532 RSTPDN (hardware reset at start) and P32/REQ
        # (wake-up); -1 = not wired, the usual 4-wire I2C hookup.
        self.declare_parameter('reset_pin', -1)
        self.declare_parameter('req_pin', -1)
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('mock_hardware', False)

        self.polling_rate = self.get_parameter('polling_rate').value
        
        # Publishers
        self.uid_pub = self.create_publisher(String, '~/tag_uid', 10)
        self.detected_pub = self.create_publisher(Bool, '~/tag_detected', 10)

        self.last_uid = None

        bus = int(self.get_parameter('i2c_bus').value)
        if self.get_parameter('mock_hardware').value:
            self.pn532 = _SimulatedPN532()
            _, ver, rev, _ = self.pn532.firmware_version
            self.get_logger().warning('PN532: running in MOCK mode')
        else:
            try:
                from adafruit_pn532.i2c import PN532_I2C
                # PN532 I2C address 0x24
                self.pn532 = PN532_I2C(blinka_i2c(bus), debug=False,
                                       reset=self._pin('reset_pin'), req=self._pin('req_pin'))
                _, ver, rev, _ = self.pn532.firmware_version   # the first command: is it there?
                self.pn532.SAM_configuration()  # standard reader mode
            except Exception as e:  # noqa: BLE001 - library missing, no device, wrong pins
                hardware_unavailable(self, f'PN532 NFC reader at 0x24 on I2C bus {bus} '
                                     '(switches set to I2C?)', e)
        self.get_logger().info(f"Found PN532 (Firmware v{ver}.{rev})")

        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def _pin(self, name):
        """digitalio pin for a BCM number parameter, None when it is -1."""
        bcm = int(self.get_parameter(name).value)
        if bcm < 0:
            return None
        import board
        from digitalio import DigitalInOut
        return DigitalInOut(getattr(board, f'D{bcm}'))

    def timer_callback(self):
        try:
            # Check for card (timeout=0.5s)
            uid = self.pn532.read_passive_target(timeout=0.1)
            
            if uid:
                # Convert bytearray to Hex String (e.g. "4A 3C 1D ...")
                uid_hex = " ".join([hex(i) for i in uid]).upper().replace("0X", "")
                
                # Only publish log if new tag
                if uid != self.last_uid:
                    self.get_logger().info(f"Tag Detected: {uid_hex}")
                    self.last_uid = uid
                
                self.uid_pub.publish(String(data=uid_hex))
                self.detected_pub.publish(Bool(data=True))
            else:
                self.last_uid = None
                self.detected_pub.publish(Bool(data=False))

        except RuntimeError as e:
            # "Response too short" etc. can happen if I2C bus is noisy
            self.get_logger().debug(f"NFC Read Error: {e}")
        except Exception as e:
            self.get_logger().error(f"Critical NFC Error: {e}", throttle_duration_sec=10.0)

def main(args=None):
    rclpy.init(args=args)
    node = NFCReaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
