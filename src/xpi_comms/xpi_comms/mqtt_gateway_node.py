import json
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import String

from xpi_comms.mqtt_common import DEFAULT_PASSWORD_ENV, MqttConfigError, connected_ok, make_client, mqtt_settings

CLIENT_ID = 'xpi_robot'

class MQTTGatewayNode(Node):
    """
    Advanced ROS2 to MQTT Gateway.
    Supports multiple topics, JSON packaging, and various data types.
    Authentication and TLS: see mqtt_common.
    """

    def __init__(self, mqtt=None):
        super().__init__('mqtt_gateway_node')

        # 1. Parameters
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
        # A [] default is typed BYTE_ARRAY by rclpy, so a list from YAML/launch would be
        # rejected (InvalidParameterTypeException); dynamic typing accepts the real list.
        self.declare_parameter('topics_to_mqtt', [], ParameterDescriptor(dynamic_typing=True)) # List of ROS topics to publish to MQTT
        self.declare_parameter('mqtt_prefix', 'xpi_robot/') # Prefix for all MQTT topics

        settings = mqtt_settings(self, {name: self.get_parameter(name).value for name in (
            'broker_address', 'broker_port', 'client_id', 'username', 'password_env', 'password_file',
            'tls', 'ca_file', 'cert_file', 'key_file', 'tls_insecure', 'allow_insecure_password')})
        self.topics_to_mqtt = self.get_parameter('topics_to_mqtt').value
        self.prefix = self.get_parameter('mqtt_prefix').value

        # 2. MQTT Setup (connects in the background, reconnects by itself)
        self.cmd_topic = f"{self.prefix}cmd"
        self.ros_pub = self.create_publisher(String, '~/mqtt_rx', 10)
        self.mqtt_client = make_client(self, settings, self.on_mqtt_connect, self.on_mqtt_message, mqtt)

        # 3. Dynamic ROS Subscriptions (ROS -> MQTT)
        self.subs = []
        for topic in self.topics_to_mqtt:
            # We subscribe to any message type and convert to JSON
            # For simplicity in this block, we assume common types or Strings
            sub = self.create_subscription(
                String, # Default to String for raw proxying
                topic,
                lambda msg, t=topic: self.ros_to_mqtt_callback(msg, t),
                10
            )
            self.subs.append(sub)
            self.get_logger().info(f"Gateway: Forwarding ROS topic {topic} to MQTT")

        # 4. JSON Command Subscriber (MQTT -> ROS)
        # We listen to a single command topic on MQTT (<prefix>cmd) and publish it on ~/mqtt_rx

    def on_mqtt_connect(self, client, userdata, flags, reason_code, properties):
        if connected_ok(reason_code):
            self.get_logger().info("Connected to MQTT Broker!")
            client.subscribe(self.cmd_topic)
            self.get_logger().info(f"Listening for MQTT commands on: {self.cmd_topic}")
        else:
            self.get_logger().error(f"MQTT broker refused the connection: {reason_code}")

    def on_mqtt_message(self, client, userdata, msg):
        """Dispatches MQTT messages to internal ROS topics."""
        try:
            payload = msg.payload.decode('utf-8')
            self.get_logger().info(f"MQTT Command received: {payload}")
            
            # Simple dispatch logic: if it's JSON, we could route it
            # For now, just publish to internal RX topic
            ros_msg = String()
            ros_msg.data = payload
            self.ros_pub.publish(ros_msg)
            
        except Exception as e:
            self.get_logger().warn(f"Failed to process MQTT message: {e}")

    def ros_to_mqtt_callback(self, msg, topic_name):
        """Forwards ROS messages to MQTT with prefix."""
        mqtt_topic = self.prefix + topic_name.strip('/')
        try:
            # Try to see if it's a standard message with .data
            data = msg.data if hasattr(msg, 'data') else str(msg)
            
            # Pack into JSON for better IoT integration
            payload = json.dumps({
                "source": "ros2",
                "topic": topic_name,
                "value": data,
                "timestamp": time.time()
            })
            
            self.mqtt_client.publish(mqtt_topic, payload)
        except Exception as e:
            self.get_logger().error(f"Failed to forward {topic_name}: {e}")

    def destroy_node(self):
        self.mqtt_client.loop_stop()
        self.mqtt_client.disconnect()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    try:
        node = MQTTGatewayNode()
    except MqttConfigError as e:
        error = str(e)
    else:
        error = None
    if error:
        rclpy.logging.get_logger('mqtt_gateway_node').fatal(error)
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
