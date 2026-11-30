"""MQTT connection shared by mqtt_bridge_node and mqtt_gateway_node: auth, TLS, reconnects.

* The password is never a ROS parameter (anyone on the robot can read parameters with
  ``ros2 param get``): it comes from the environment variable named by ``password_env``
  (default ``XPI_MQTT_PASSWORD``) or from ``password_file``.
* ``tls: true`` encrypts the connection and checks the broker's certificate (``ca_file``, or the
  system CAs) and host name; ``cert_file`` / ``key_file`` add a client certificate.
* A password is not sent in clear text to a broker on another machine: without TLS the node
  refuses to start, unless ``allow_insecure_password`` says otherwise.
* The client connects in the background and reconnects by itself (the broker may start later).

Both nodes declare the same connection parameters: broker_address, broker_port, client_id,
username, password_env, password_file, tls, ca_file, cert_file, key_file, tls_insecure,
allow_insecure_password.
"""
import ipaddress
import os
import socket
import ssl
import stat
import time

DEFAULT_PASSWORD_ENV = 'XPI_MQTT_PASSWORD'


class MqttConfigError(ValueError):
    pass


def _is_local(host):
    if host in ('localhost', ''):
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        try:
            return ipaddress.ip_address(socket.gethostbyname(host)).is_loopback
        except OSError:
            return False


def read_password(node, password_env, password_file):
    """(password or None, where it came from). The file wins over the environment."""
    if password_file:
        path = os.path.expanduser(password_file)
        try:
            mode = os.stat(path).st_mode
            with open(path) as f:
                password = f.read().strip()
        except OSError as e:
            raise MqttConfigError(f'cannot read password_file {path}: {e}')
        if mode & (stat.S_IRWXG | stat.S_IRWXO):
            node.get_logger().warn(f'{path} is readable by other users; chmod 600 it')
        return password or None, path
    if password_env and os.environ.get(password_env):
        return os.environ[password_env], f'${password_env}'
    return None, None


def mqtt_settings(node, params):
    """Validated connection settings from the node's connection parameters {name: value}."""
    p = params.__getitem__
    s = {
        'host': p('broker_address'),
        'port': int(p('broker_port')),
        'client_id': p('client_id'),
        'username': p('username'),
        'tls': bool(p('tls')),
        'ca_file': p('ca_file'),
        'cert_file': p('cert_file'),
        'key_file': p('key_file'),
        'tls_insecure': bool(p('tls_insecure')),
    }
    s['password'], source = read_password(node, p('password_env'), p('password_file'))
    if s['password'] and not s['username']:
        raise MqttConfigError(f'a password is set ({source}) but no username')
    if s['password'] and not s['tls'] and not _is_local(s['host']) and not p('allow_insecure_password'):
        raise MqttConfigError(
            f'refusing to send the MQTT password in clear text to {s["host"]}: set tls:=true '
            '(broker_port usually 8883), or allow_insecure_password:=true on a trusted network')
    if (s['cert_file'] or s['key_file'] or s['ca_file'] or s['tls_insecure']) and not s['tls']:
        raise MqttConfigError('ca_file / cert_file / key_file / tls_insecure need tls:=true')
    if bool(s['cert_file']) != bool(s['key_file']):
        raise MqttConfigError('a client certificate needs both cert_file and key_file')
    s['password_source'] = source
    return s


def make_client(node, settings, on_connect, on_message, mqtt=None):
    """A paho-mqtt 2.x client, configured and connecting in the background."""
    if mqtt is None:
        import paho.mqtt.client as mqtt
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=settings['client_id'] or '')
    if settings['username']:
        client.username_pw_set(settings['username'], settings['password'])
    if settings['tls']:
        client.tls_set(ca_certs=os.path.expanduser(settings['ca_file']) or None,
                       certfile=os.path.expanduser(settings['cert_file']) or None,
                       keyfile=os.path.expanduser(settings['key_file']) or None,
                       cert_reqs=ssl.CERT_REQUIRED, tls_version=ssl.PROTOCOL_TLS_CLIENT)
        if settings['tls_insecure']:
            node.get_logger().warn('tls_insecure: the broker certificate host name is NOT checked')
            client.tls_insecure_set(True)
    client.on_connect = on_connect
    client.on_message = on_message

    def on_disconnect(client, userdata, flags, reason_code, properties):
        if reason_code != 0:
            node.get_logger().warn(f'MQTT disconnected ({reason_code}); reconnecting')
    client.on_disconnect = on_disconnect

    last_fail = [0.0]

    def on_connect_fail(client, userdata):
        now = time.monotonic()
        if now - last_fail[0] > 30.0:          # paho retries every few seconds: log every 30 s
            last_fail[0] = now
            hint = (' (TLS: is the broker certificate signed by ca_file / a system CA, for this host name?)'
                    if settings['tls'] else '')
            node.get_logger().error(f'Cannot connect to MQTT broker {settings["host"]}:{settings["port"]}'
                                    f'{hint}; retrying')
    client.on_connect_fail = on_connect_fail
    client.reconnect_delay_set(min_delay=1, max_delay=30)
    client.connect_async(settings['host'], settings['port'], keepalive=60)
    client.loop_start()
    auth = f', user {settings["username"]} (password from {settings["password_source"]})' \
        if settings['username'] else ''
    node.get_logger().info(f'MQTT broker {settings["host"]}:{settings["port"]}'
                           f'{" over TLS" if settings["tls"] else ""}{auth}')
    return client


def connected_ok(reason_code):
    """paho 2.x on_connect: True when the broker accepted the connection."""
    return not getattr(reason_code, 'is_failure', reason_code != 0)
