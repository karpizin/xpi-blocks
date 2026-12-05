from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import String
from xpi_llm.llm_clients import LLMClient
from xpi_llm.llm_params import declare_llm_parameters, llm_client_from_parameters
import threading
import math
from xpi_commons.run import run_node

class SonarPatternAnalyzerNode(Node):
    """
    ROS2 Node that analyzes simple patterns in sonar data using an LLM.
    Subscribes to sensor_msgs/Range and publishes std_msgs/String with LLM analysis.
    """

    def __init__(self):
        super().__init__('sonar_pattern_analyzer_node')

        # 1. Declare Parameters
        declare_llm_parameters(self)   # llm_client_type, llm_model, llm_api_key, llm_base_url, ...
        self.declare_parameter('history_size', 30) # More data for pattern detection
        self.declare_parameter('analysis_interval_sec', 10.0) # How often to analyze
        self.declare_parameter('llm_temperature', 0.5)
        self.declare_parameter('llm_max_tokens', 150)
        self.declare_parameter('sonar_topic', '/sonar_front/range')

        # 2. Read Parameters
        self.history_size = self.get_parameter('history_size').value
        self.analysis_interval = self.get_parameter('analysis_interval_sec').value
        self.llm_temperature = self.get_parameter('llm_temperature').value
        self.llm_max_tokens = self.get_parameter('llm_max_tokens').value
        self.sonar_topic = self.get_parameter('sonar_topic').value

        # 3. Initialize LLM Client
        self.llm_client: LLMClient = None
        try:
            self.llm_client = llm_client_from_parameters(self)
            self.get_logger().info(f'LLM Client initialized: {self.llm_client.get_model_name()}')
        except ValueError as e:
            self.get_logger().error(f'Failed to initialize LLM client: {e}. ')
            self.get_logger().error('Please check client type, API key, and model parameters.')
            self.llm_client = None
        except ImportError as e:
            self.get_logger().error(f'Missing LLM library: {e}. ')
            self.get_logger().error('Please install it (e.g., pip install google-genai).')
            self.llm_client = None

        self.sonar_history = []
        self.history_lock = threading.Lock() # Protect shared history access
        # One LLM request at a time: a slow model must not pile up a thread per interval
        self.request_lock = threading.Lock()

        # 4. Subscribers and Publishers
        self.range_subscription = self.create_subscription(
            Range,
            self.sonar_topic,
            self.range_callback,
            10
        )
        self.analysis_publisher = self.create_publisher(String, '~/sonar_pattern', 10)

        # 5. Analysis Timer
        self.analysis_timer = self.create_timer(self.analysis_interval, self.analyze_pattern_callback)
        self.get_logger().info(f'Subscribing to {self.sonar_topic} for sonar data.')

    def range_callback(self, msg: Range):
        """Callback for incoming sonar range data."""
        if math.isinf(msg.range): # Ignore infinite range readings
            return

        with self.history_lock:
            self.sonar_history.append((self.get_clock().now().nanoseconds / 1e9, msg.range))
            if len(self.sonar_history) > self.history_size:
                self.sonar_history.pop(0) # Keep history size limited

    def analyze_pattern_callback(self):
        """Callback to trigger LLM analysis of sonar patterns."""
        if not self.llm_client:
            self.get_logger().warn('LLM client not initialized, skipping pattern analysis.')
            return

        with self.history_lock:
            if len(self.sonar_history) < self.history_size / 2: # Need enough data
                # self.get_logger().info('Not enough sonar data for pattern analysis.')
                return
            
            # Create a copy to avoid holding the lock during LLM call
            current_history = list(self.sonar_history) 
        
        # Format history for LLM prompt
        start_time = current_history[0][0]
        formatted_readings = [f"at {t - start_time:.2f}s: {r:.2f}m" for t, r in current_history]
        
        prompt = (
            f"You are an AI assistant analyzing robot sonar data. "
            f"The robot measures distance to objects in meters. "
            f"Analyze the following sequence of sonar readings for simple, repeating, or notable patterns. "
            f"Examples: 'object at fixed distance', 'object moved from X to Y', 'object appeared/disappeared', 'ping-pong pattern', 'no clear pattern'.\n"
            f"Sonar readings ({len(formatted_readings)} points):\n"
            f"{'; '.join(formatted_readings)}\n"
            f"What simple patterns do you observe? Be concise. Start directly with the pattern description."
        )

        # Offload LLM call to a separate thread to not block ROS2 spin; skip this interval
        # while the previous request is still running
        if not self.request_lock.acquire(blocking=False):
            self.get_logger().info('Previous LLM request still running, skipping this interval.',
                                   throttle_duration_sec=60.0)
            return
        try:
            threading.Thread(target=self._run_request, args=(prompt,), daemon=True).start()
        except BaseException:
            self.request_lock.release()
            raise

    def _run_request(self, prompt: str):
        try:
            self._call_llm_for_analysis(prompt)
        finally:
            self.request_lock.release()

    def _call_llm_for_analysis(self, prompt: str):
        """Internal method to call LLM, run in a separate thread."""
        try:
            self.get_logger().debug(f"Sending prompt to LLM: {prompt}")
            llm_response, _ = self.llm_client.generate( # No tools needed here
                prompt,
                temperature=self.llm_temperature,
                max_tokens=self.llm_max_tokens
            )
            if llm_response:
                self.get_logger().info(f'LLM Pattern Analysis: {llm_response}')
                msg = String()
                msg.data = llm_response
                self.analysis_publisher.publish(msg)
            else:
                self.get_logger().warn('LLM returned an empty response.')
        except Exception as e:
            self.get_logger().error(f'Error during LLM pattern analysis: {e}')

def main(args=None):
    return run_node(SonarPatternAnalyzerNode, args)

if __name__ == '__main__':
    main()
