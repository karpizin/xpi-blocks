"""xpi_top: discovers sensor topics, formats their values and shows them in a textual table."""
import asyncio

import pytest
from sensor_msgs.msg import BatteryState, FluidPressure, Illuminance, Range, RelativeHumidity, Temperature
from std_msgs.msg import Float32, Int32, String

pytest.importorskip('textual')


@pytest.fixture
def monitor(ros):
    from xpi_tools.xpi_top import SensorMonitor
    return SensorMonitor()


@pytest.mark.parametrize('msg,text', [
    (Temperature(temperature=21.456), '21.46 °C'),
    (Illuminance(illuminance=312.34), '312.3 Lux'),
    (RelativeHumidity(relative_humidity=45.67), '45.7 %'),
    (BatteryState(voltage=11.84, current=-0.5, temperature=30.0), '11.84 V | -0.500 A'),
    (Range(range=1.234), '1.23 m'),
    (FluidPressure(fluid_pressure=101325.0), '1013.25 hPa'),
    (Float32(data=0.12345), '0.123'),
    (Int32(data=7), '7'),
    (String(data='armed'), 'armed'),
])
def test_values_are_formatted(monitor, msg, text):
    monitor.data_callback('/t', msg)
    assert monitor.sensor_data['/t'] == text


def test_scan_subscribes_once_to_supported_types(monitor, monkeypatch):
    topics = [('/aht20/temperature', ['sensor_msgs/msg/Temperature']),
              ('/cmd_vel', ['geometry_msgs/msg/Twist']),
              ('/battery', ['sensor_msgs/msg/BatteryState'])]
    monkeypatch.setattr(monitor, 'get_topic_names_and_types', lambda: topics)
    monitor.scan_topics()
    monitor.scan_topics()
    assert sorted(monitor.subs) == ['/aht20/temperature', '/battery']
    assert len(monitor.subscriptions_) == 2
    sub = monitor.subs['/aht20/temperature']
    sub.callback(Temperature(temperature=19.0))
    assert monitor.sensor_data == {'/aht20/temperature': '19.00 °C'}


def test_table_shows_the_values_sorted(monitor):
    from textual.widgets import DataTable
    from xpi_tools.xpi_top import XPITopApp

    monitor.sensor_data.update({'/z': '1', '/a': '2'})

    async def run():
        app = XPITopApp(monitor)
        async with app.run_test() as pilot:
            app.update_table()
            await pilot.pause()
            table = app.query_one(DataTable)
            rows = [table.get_row_at(i) for i in range(table.row_count)]
            await pilot.press('q')
        return rows
    assert asyncio.run(run()) == [['/a', '2'], ['/z', '1']]


def test_main_runs_the_app_and_cleans_up(ros, monkeypatch):
    from xpi_tools import xpi_top
    ran = []
    monkeypatch.setattr(xpi_top.XPITopApp, 'run', lambda self: ran.append(self.ros_node))
    monkeypatch.setattr(xpi_top.rclpy, 'spin', lambda node: None)
    xpi_top.main([])
    assert len(ran) == 1 and ran[0].destroyed
