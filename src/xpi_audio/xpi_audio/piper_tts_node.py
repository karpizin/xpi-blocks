#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import subprocess
import json
import os

DEFAULT_SAMPLE_RATE = 22050  # medium/high Piper voices; low ones are 16000


def voice_config(model_path, config_path=''):
    """(path, sample_rate) of the voice's .onnx.json; Piper looks next to the model by default."""
    path = config_path or model_path + '.json'
    try:
        with open(path) as f:
            return path, int(json.load(f)['audio']['sample_rate'])
    except (OSError, ValueError, KeyError, TypeError):
        return None, None

class PiperTtsNode(Node):
    """
    Local Text-to-Speech node using the Piper neural TTS engine.
    Subscribes to ~/say (String) and plays audio via system's default output.
    """
    def __init__(self):
        super().__init__('piper_tts_node')

        # 1. Parameters
        self.declare_parameter('model_path', '/usr/share/piper/voices/en_US-amy-low.onnx')
        self.declare_parameter('config_path', '')  # voice .onnx.json; '' = <model_path>.json
        self.declare_parameter('piper_bin', 'piper')
        self.declare_parameter('speed', 1.0)
        
        self.model_path = self.get_parameter('model_path').value
        self.piper_bin = self.get_parameter('piper_bin').value
        self.speed = self.get_parameter('speed').value
        # aplay must play at the voice's own rate: a 16 kHz "low" voice at 22050 Hz sounds
        # high-pitched and fast.
        self.config_path, self.sample_rate = voice_config(
            self.model_path, self.get_parameter('config_path').value)
        if self.config_path is None:
            self.sample_rate = DEFAULT_SAMPLE_RATE
            self.get_logger().warn(f'Voice config not found (config_path or {self.model_path}.json): '
                                   f'assuming {DEFAULT_SAMPLE_RATE} Hz')

        # 2. Subscription
        self.create_subscription(String, '~/say', self.say_callback, 10)

        # 3. Check for piper availability
        if not self.check_piper():
            self.get_logger().error(f"Piper binary '{self.piper_bin}' not found! Install it or set 'piper_bin' parameter.")

        self.get_logger().info(f"Piper TTS Node initialized. Using model: {os.path.basename(self.model_path)}")

    def check_piper(self):
        try:
            subprocess.run([self.piper_bin, '--version'], capture_output=True)
            return True
        except FileNotFoundError:
            return False

    def piper_command(self):
        cmd = [self.piper_bin, '--model', self.model_path,
               '--length_scale', str(1.0 / self.speed), '--output_raw']
        if self.config_path:
            cmd += ['--config', self.config_path]
        return cmd

    def say_callback(self, msg):
        text = msg.data.strip()
        if not text:
            return

        self.get_logger().info(f"Speaking: '{text}'")
        
        try:
            # We pipe text to piper, and its output to aplay
            # Command: echo "text" | piper --model model.onnx --output_raw | aplay -r 22050 -f S16_LE -t raw
            
            piper_process = subprocess.Popen(self.piper_command(), stdin=subprocess.PIPE,
                                             stdout=subprocess.PIPE)
            aplay_cmd = ['aplay', '-r', str(self.sample_rate), '-f', 'S16_LE', '-t', 'raw']
            aplay_process = subprocess.Popen(aplay_cmd, stdin=piper_process.stdout)
            piper_process.stdout.close()  # aplay owns the pipe now
            # Text on stdin, not through `echo`: no shell, no option parsing of the text
            piper_process.stdin.write((text + '\n').encode())
            piper_process.stdin.close()
            aplay_process.wait()
            piper_process.wait()
            
        except Exception as e:
            self.get_logger().error(f"Failed to play TTS: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PiperTtsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
