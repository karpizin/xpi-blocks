from rclpy.node import Node
from std_msgs.msg import String, Float32
from .llm_clients import llm_client_factory
import sounddevice as sd
import scipy.io.wavfile as wav
import io
import threading
from xpi_commons.run import run_node

class AudioPatternAnalyzer(Node):
    def __init__(self):
        super().__init__('audio_pattern_analyzer')
        
        # Parameters
        self.declare_parameter('llm_provider', 'gemini')
        # Audio input: only the Gemini API takes WAV in this client (Gemini models; Gemma 4 E2B/E4B
        # understand audio too but Ollama's API takes no audio).
        self.declare_parameter('llm_model', '')   # '' = the client's default
        self.declare_parameter('api_key', '')
        self.declare_parameter('db_threshold', -30.0) 
        self.declare_parameter('record_duration', 4.0) # Increased for better context
        self.declare_parameter('cooldown', 5.0) 
        self.declare_parameter('sample_rate', 16000)
        # Sound level that triggers a recording: audio_level_node publishes it on ~/db
        self.declare_parameter('db_topic', '/audio_level_node/db')

        provider = self.get_parameter('llm_provider').value
        model = self.get_parameter('llm_model').value
        api_key = self.get_parameter('api_key').value   # '' = the provider's environment variable
        
        self.threshold = self.get_parameter('db_threshold').value
        self.record_duration = self.get_parameter('record_duration').value
        self.cooldown = self.get_parameter('cooldown').value
        self.fs = self.get_parameter('sample_rate').value

        # LLM Client
        self.llm = llm_client_factory(provider, api_key=api_key, model=model)

        # State
        self.is_recording = False
        self.last_analysis_time = 0.0
        
        # Publishers
        self.class_pub = self.create_publisher(String, '~/classification', 10)
        self.summary_pub = self.create_publisher(String, '~/summary', 10)

        # Subscriber to real-time dB level
        # It used to listen to 'audio_level/db', which no node publishes
        self.db_sub = self.create_subscription(Float32, self.get_parameter('db_topic').value,
                                               self.db_callback, 10)

        self.get_logger().info(f"Audio Pattern Analyzer initialized using {provider}:{self.llm.get_model_name()}")

    def db_callback(self, msg):
        """Triggers recording if threshold is exceeded and cooldown passed."""
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        if msg.data > self.threshold and not self.is_recording:
            if current_time - self.last_analysis_time > self.cooldown:
                self.get_logger().info(f"Noise threshold exceeded ({msg.data:.1f} dB). Starting recording...")
                # set here, not in the thread: the next dB message (10+ per second) came before
                # the thread ran and started a second recording of the same sound
                self.is_recording = True
                threading.Thread(target=self.record_and_analyze, daemon=True).start()

    def record_and_analyze(self):
        """Records a snippet of audio and sends it to LLM."""
        self.is_recording = True
        try:
            # Record audio
            recording = sd.rec(int(self.record_duration * self.fs), samplerate=self.fs, channels=1)
            sd.wait() # Wait until recording is finished
            
            # Convert to WAV in memory
            buffer = io.BytesIO()
            wav.write(buffer, self.fs, recording)
            audio_bytes = buffer.getvalue()

            self.get_logger().info("Recording finished. Sending to LLM for analysis...")

            prompt = (
                "You are an expert audio analysis system for a mobile robot. "
                "Analyze this audio clip and provide: "
                "1. Main Category (Speech, Music, Animal, Emergency, Industrial, Domestic, etc.) "
                "2. Specific Sound (e.g., 'A golden retriever barking', 'A person speaking Russian with a calm tone') "
                "3. Urgency Level (Low, Medium, High) "
                "4. Action Suggestion for the robot. "
                "Respond in a structured format: Category: [Name] | Detail: [Text] | Urgency: [Level] | Action: [Text]"
            )

            # Use LLM to analyze (MIME type for WAV is audio/wav)
            response, _ = self.llm.generate(prompt, media_data=audio_bytes, mime_type="audio/wav")

            if response:
                # Publish Classification
                class_msg = String()
                if "|" in response:
                    class_msg.data = response.split("|")[0].replace("Category:", "").strip()
                else:
                    class_msg.data = response[:50]
                self.class_pub.publish(class_msg)

                # Publish Full Summary
                summary_msg = String()
                summary_msg.data = response
                self.summary_pub.publish(summary_msg)
                
                self.get_logger().info(f"Analysis Complete: {response}")

        except Exception as e:
            self.get_logger().error(f"Failed to record or analyze: {e}")
        
        finally:
            self.is_recording = False
            self.last_analysis_time = self.get_clock().now().nanoseconds / 1e9

def main(args=None):
    return run_node(AudioPatternAnalyzer, args)

if __name__ == '__main__':
    main()
