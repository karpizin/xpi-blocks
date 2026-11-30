"""Sensor topics mcp_server_node reads as robot context.

The same table as in mcp_agent_node (which keeps its own copy so that its parameters stay
declared literally); tests/test_mcp_server.py checks that the two do not drift apart.

Each entry: (resource key, topic parameter, message type, value from the message). The topic
parameter defaults (declared by each node) are where the repository's nodes publish when
started with their launch files.
"""
from sensor_msgs.msg import Illuminance, RelativeHumidity, Temperature
from std_msgs.msg import Float32, Int32, String


def _pct(msg):
    """sensor_msgs/RelativeHumidity carries 0.0-1.0; the model is told percent."""
    return round(msg.relative_humidity * 100.0, 1)


# (resource key, topic parameter, message type, value from the message)
SENSOR_RESOURCES = [
    ('co2_ppm', 'co2_topic', Int32, lambda m: m.data),
    ('noise_db', 'noise_topic', Float32, lambda m: round(m.data, 1)),
    ('temp_c', 'temperature_topic', Temperature, lambda m: round(m.temperature, 2)),
    ('hum_pct', 'humidity_topic', RelativeHumidity, _pct),
    ('light_lux', 'light_topic', Illuminance, lambda m: round(m.illuminance, 1)),
    ('uv_risk', 'uv_topic', String, lambda m: m.data),
    ('eco2_sgp30_ppm', 'eco2_topic', Int32, lambda m: m.data),
    ('tvoc_sgp30_ppb', 'tvoc_topic', Int32, lambda m: m.data),
    ('temp_c_precise', 'temperature_precise_topic', Temperature, lambda m: round(m.temperature, 2)),
    ('hum_pct_precise', 'humidity_precise_topic', RelativeHumidity, _pct),
]

# topic parameter -> default topic
SENSOR_TOPIC_DEFAULTS = {
    'co2_topic': '/scd4x/co2',
    'noise_topic': '/audio_level_node/db',
    'temperature_topic': '/aht20/temperature',
    'humidity_topic': '/aht20/humidity',
    'light_topic': '/bh1750/illuminance',
    'uv_topic': '/veml6070/uv_index_level',
    'eco2_topic': '/sgp30_node/eco2',
    'tvoc_topic': '/sgp30_node/tvoc',
    'temperature_precise_topic': '/htu21d_node/temperature',
    'humidity_precise_topic': '/htu21d_node/humidity',
}
