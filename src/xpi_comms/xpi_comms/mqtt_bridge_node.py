#!/usr/bin/env python3
"""ROS 2 <-> MQTT bridge for one pair of topics: ~/tx goes to MQTT, MQTT comes in on ~/rx.

Authentication and TLS: see mqtt_common.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from xpi_comms.mqtt_common import DEFAULT_PASSWORD_ENV, MqttConfigError, connected_ok, make_client, mqtt_settings

CLIENT_ID = ''   # '' = a random client ID


class MQTTBridgeNode(Node):
    def __init__(self, mqtt=None):
        super().__init__('mqtt_bridge_node')

        # Connection (see mqtt_common): the password comes from password_env / password_file,
        # never from a parameter.
        self.declare_parameter('broker_address', 'localhost')
        self.declare_parameter('broker_port', 1883)        # 8883 is the usual MQTT-over-TLS port
        self.declare_parameter('client_id', CLIENT_ID)
        self.declare_parameter('username', '')
        self.declare_parameter('password_env', DEFAULT_PASSWORD_ENV)
        self.declare_parameter('password_file', '')
        self.declare_parameter('tls', False)
        self.declare_parameter('ca_file', '')               # '' = the system CA certificates
        self.declare_parameter('cert_file', '')             # client certificate (optional)
        self.declare_parameter('key_file', '')
        self.declare_parameter('tls_insecure', False)       # skip the host-name check (test brokers)
        self.declare_parameter('allow_insecure_password', False)
        self.declare_parameter('mqtt_topic_sub', 'robot/rx')   # MQTT -> ROS ~/rx
        self.declare_parameter('mqtt_topic_pub', 'robot/tx')   # ROS ~/tx -> MQTT

        settings = mqtt_settings(self, {name: self.get_parameter(name).value for name in (
            'broker_address', 'broker_port', 'client_id', 'username', 'password_env', 'password_file',
            'tls', 'ca_file', 'cert_file', 'key_file', 'tls_insecure', 'allow_insecure_password')})
        self.topic_sub = self.get_parameter('mqtt_topic_sub').value
        self.topic_pub = self.get_parameter('mqtt_topic_pub').value

        self.ros_pub = self.create_publisher(String, '~/rx', 10)
        self.ros_sub = self.create_subscription(String, '~/tx', self.ros_tx_callback, 10)
        self.client = make_client(self, settings, self.on_connect, self.on_message, mqtt)

    def on_connect(self, client, userdata, flags, reason_code, properties):
        if connected_ok(reason_code):
            self.get_logger().info(f'Connected to the MQTT broker; subscribing to {self.topic_sub}')
            client.subscribe(self.topic_sub)
        else:
            self.get_logger().error(f'MQTT broker refused the connection: {reason_code}')

    def on_message(self, client, userdata, msg):
        try:
            self.ros_pub.publish(String(data=msg.payload.decode('utf-8')))
        except UnicodeDecodeError as e:
            self.get_logger().warn(f'Ignoring a non-UTF-8 MQTT message on {msg.topic}: {e}')

    def ros_tx_callback(self, msg):
        self.client.publish(self.topic_pub, msg.data)

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = MQTTBridgeNode()
    except MqttConfigError as e:
        error = str(e)
    else:
        error = None
    if error:
        rclpy.logging.get_logger('mqtt_bridge_node').fatal(error)
        rclpy.try_shutdown()
        return
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
