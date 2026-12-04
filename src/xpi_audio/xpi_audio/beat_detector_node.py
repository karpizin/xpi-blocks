import threading
import time

from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float32MultiArray
import numpy as np
import pyaudio
from xpi_commons.run import run_node
from xpi_audio.spectrum import AutoGain, spectrum_bands
try:
    import aubio
except ImportError:
    aubio = None

class BeatDetectorNode(Node):
    def __init__(self):
        super().__init__('beat_detector_node')
        
        # Parameters
        self.declare_parameter('device_index', -1) # -1 for default
        self.declare_parameter('sample_rate', 44100)
        self.declare_parameter('buffer_size', 512)
        self.declare_parameter('hop_size', 256)
        self.declare_parameter('spectrum_bands', 16)    # /audio/spectrum for the LED equalizer; 0 = off
        self.declare_parameter('spectrum_rate', 30.0)   # Hz
        self.declare_parameter('spectrum_window', 2048) # samples of each FFT
        
        rate = self.get_parameter('sample_rate').value
        self.buffer_size = self.get_parameter('buffer_size').value
        self.hop_size = self.get_parameter('hop_size').value
        
        # Publishers
        self.beat_pub = self.create_publisher(Float32, '/audio/beat', 10)
        self.is_beat_pub = self.create_publisher(Bool, '/audio/is_beat', 10)
        self.rate = rate
        self.n_bands = int(self.get_parameter('spectrum_bands').value)
        spectrum_rate = float(self.get_parameter('spectrum_rate').value)
        window = int(self.get_parameter('spectrum_window').value)
        if self.n_bands < 0 or (self.n_bands and not (spectrum_rate > 0 and window >= 64)):
            raise ValueError('spectrum_bands >= 0, spectrum_rate > 0, spectrum_window >= 64')
        if self.n_bands:
            self.spectrum_pub = self.create_publisher(Float32MultiArray, '/audio/spectrum', 5)
            self.spectrum_period = 1.0 / spectrum_rate
            self.window = np.zeros(window, dtype=np.float32)
            self.gain = AutoGain()
            self.last_spectrum = 0.0
        
        # Audio Setup
        self.p = pyaudio.PyAudio()
        self.stream = self.p.open(
            format=pyaudio.paFloat32,
            channels=1,
            rate=rate,
            input=True,
            input_device_index=self.get_parameter('device_index').value,
            frames_per_buffer=self.hop_size
        )
        
        # Aubio Setup
        if aubio:
            self.tempo = aubio.tempo("default", self.buffer_size, self.hop_size, rate)
            self.get_logger().info("Using Aubio for high-precision beat tracking.")
        else:
            self.get_logger().warn("Aubio not found. Falling back to energy-based detection.")
            self.prev_energy = 0
            
        # stream.read() blocks for one hop (~6 ms at 44.1 kHz): in a 1 ms timer it held the
        # executor, so the node could not serve anything else. Audio is read in its own thread.
        self._running = True
        self._thread = threading.Thread(target=self._audio_loop, daemon=True)
        self._thread.start()
        self.get_logger().info("Beat Detector Node started.")

    def _audio_loop(self):
        while self._running:
            self.process_audio()

    def process_audio(self):
        try:
            data = self.stream.read(self.hop_size, exception_on_overflow=False)
            samples = np.frombuffer(data, dtype=np.float32)
            if self.n_bands:
                self._spectrum(samples)
            
            is_beat = False
            confidence = 0.0
            
            if aubio:
                if self.tempo(samples):
                    is_beat = True
                    confidence = self.tempo.get_confidence()
            else:
                # Simple energy-based detection (fallback)
                energy = np.sum(samples**2) / len(samples)
                if energy > self.prev_energy * 1.5 and energy > 0.001:
                    is_beat = True
                    confidence = min(1.0, energy * 100)
                self.prev_energy = energy

            if is_beat:
                msg = Float32()
                msg.data = float(confidence)
                self.beat_pub.publish(msg)
                
                bool_msg = Bool()
                bool_msg.data = True
                self.is_beat_pub.publish(bool_msg)
                
        except Exception as e:
            self.get_logger().error(f"Audio error: {e}", throttle_duration_sec=5.0)
            time.sleep(0.1)   # a broken stream must not spin the thread

    def _spectrum(self, samples):
        k = min(len(samples), len(self.window))
        self.window = np.roll(self.window, -k)
        self.window[-k:] = samples[-k:]
        now = time.monotonic()
        dt = now - self.last_spectrum
        if dt < self.spectrum_period:
            return
        self.last_spectrum = now
        levels = self.gain(spectrum_bands(self.window, self.rate, self.n_bands), min(dt, 1.0))
        self.spectrum_pub.publish(Float32MultiArray(data=[float(v) for v in levels]))

    def destroy_node(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.stream.stop_stream()
        self.stream.close()
        self.p.terminate()
        super().destroy_node()

def main(args=None):
    return run_node(BeatDetectorNode, args)

if __name__ == '__main__':
    main()
