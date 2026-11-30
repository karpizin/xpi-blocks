#!/usr/bin/env python3
import collections
import json
import os
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String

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

    Speech runs in its own thread, so the node keeps handling messages while it talks:
    ~/say (String) queues a phrase, ~/say_now (String) interrupts the current one and drops the
    queue, ~/stop (Empty) silences it. ~/speaking (Bool) is true while audio plays (mute a
    microphone with it, so the robot does not hear itself).
    """
    def __init__(self):
        super().__init__('piper_tts_node')

        # 1. Parameters
        self.declare_parameter('model_path', '/usr/share/piper/voices/en_US-amy-low.onnx')
        self.declare_parameter('config_path', '')  # voice .onnx.json; '' = <model_path>.json
        self.declare_parameter('piper_bin', 'piper')
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('queue_size', 5)    # phrases waiting; the oldest is dropped beyond
        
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

        # 2. Speech thread, queue and topics
        self.queue = collections.deque(maxlen=max(1, int(self.get_parameter('queue_size').value)))
        self.cv = threading.Condition()
        self.current = None        # (piper, aplay) processes of the phrase being spoken
        self.running = True
        self.speaking_pub = self.create_publisher(Bool, '~/speaking', 10)
        self.create_subscription(String, '~/say', self.say_callback, 10)
        self.create_subscription(String, '~/say_now', self.say_now_callback, 10)
        self.create_subscription(Empty, '~/stop', lambda _msg: self.stop(), 10)
        self.worker = threading.Thread(target=self._speak_loop, name='piper', daemon=True)
        self.worker.start()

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
        """Queue a phrase; returns at once (the speech thread plays it)."""
        text = msg.data.strip()
        if not text:
            return
        with self.cv:
            if len(self.queue) == self.queue.maxlen:
                self.get_logger().warning(f"TTS queue full, dropping '{self.queue[0]}'")
            self.queue.append(text)
            self.cv.notify()

    def say_now_callback(self, msg):
        """Interrupt the current phrase, drop the queue, speak this one."""
        self.stop()
        self.say_callback(msg)

    def stop(self):
        """Silence the current phrase and drop the queued ones."""
        with self.cv:
            self.queue.clear()
            current = self.current
        if current is not None:
            for proc in current:
                if proc.poll() is None:
                    proc.kill()

    def _spawn(self, text):
        """Start piper | aplay for one phrase; returns both processes."""
        piper = subprocess.Popen(self.piper_command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        aplay = subprocess.Popen(['aplay', '-q', '-r', str(self.sample_rate), '-f', 'S16_LE', '-t', 'raw'],
                                 stdin=piper.stdout)
        piper.stdout.close()  # aplay owns the pipe now
        # Text on stdin, not through `echo`: no shell, no option parsing of the text
        try:
            piper.stdin.write((text + '\n').encode())
            piper.stdin.close()
        except BrokenPipeError:
            pass              # piper died at once; aplay ends with it
        return piper, aplay

    def _speak_loop(self):
        while True:
            with self.cv:
                while self.running and not self.queue:
                    self.cv.wait()
                if not self.running:
                    return
                text = self.queue.popleft()
            self.get_logger().info(f"Speaking: '{text}'")
            try:
                procs = self._spawn(text)
            except OSError as e:
                self.get_logger().error(f'Failed to start TTS: {e}')
                continue
            with self.cv:
                self.current = procs
            self.speaking_pub.publish(Bool(data=True))
            try:
                for proc in reversed(procs):          # aplay ends last
                    proc.wait()
            finally:
                with self.cv:
                    self.current = None
                    idle = not self.queue
                if idle:
                    self.speaking_pub.publish(Bool(data=False))

    def destroy_node(self):
        with self.cv:
            self.running = False
            self.cv.notify_all()
        self.stop()
        self.worker.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PiperTtsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
