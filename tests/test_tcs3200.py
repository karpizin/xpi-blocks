"""TCS3200: measuring in a thread, output scaling, Hz output."""
import time

import pytest


def _wait(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


def test_scaling_pins_and_frequency_in_hz(ros):
    from gpiozero import Device
    from gpiozero.pins.mock import MockFactory
    from xpi_sensors.tcs3200_node import TCS3200Node
    Device.pin_factory = MockFactory()      # real counting path on mock pins
    ros.OVERRIDES.update({'sample_duration': 0.05, 'settle_time': 0.0, 'publish_rate': 20.0})
    node = TCS3200Node()
    try:
        assert (node.s0.value, node.s1.value) == (0, 1)      # 2 %
        out_pin = Device.pin_factory.pin(7)
        stop = [False]

        def pulses():                                        # ~1 kHz square wave on OUT
            while not stop[0]:
                out_pin.drive_high()
                time.sleep(0.0005)
                out_pin.drive_low()
                time.sleep(0.0005)
        import threading
        t = threading.Thread(target=pulses, daemon=True)
        t.start()
        pub = next(p for p in node.publishers_ if p.topic == '~/raw_frequencies')
        assert _wait(lambda: len(pub.messages) >= 2)
        stop[0] = True
        t.join()
        freqs = pub.messages[-1].data
        assert all(200 < f < 1500 for f in freqs), freqs      # Hz, not counts per window
    finally:
        node.destroy_node()
        Device.pin_factory = None


def test_rejects_unknown_scaling(ros):
    from xpi_sensors.tcs3200_node import TCS3200Node
    ros.OVERRIDES.update({'frequency_scaling': 50})
    with pytest.raises(ValueError):
        TCS3200Node()


def test_mock_publishes(ros):
    from xpi_sensors.tcs3200_node import TCS3200Node
    ros.OVERRIDES.update({'mock_hardware': True, 'sample_duration': 0.01, 'settle_time': 0.0})
    node = TCS3200Node()
    try:
        pub = next(p for p in node.publishers_ if p.topic == '~/color')
        assert _wait(lambda: pub.messages)
        assert 0.0 < pub.messages[0].r <= 1.0
    finally:
        node.destroy_node()
