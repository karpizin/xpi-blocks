from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import threading
from xpi_llm.llm_clients import llm_client_factory, parse_think
from xpi_commons.run import run_node

class VLMObserverNode(Node):
    """
    ROS2 Node that periodically captures an image from the camera topic,
    sends it to a Vision-Language Model (VLM), and publishes the analysis.
    Also supports manual triggers via a topic.
    """

    def __init__(self):
        super().__init__('vlm_observer_node')

        # Parameters
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('analysis_interval', 60.0) # Seconds (default long for periodic)
        # gemini, ollama, llamacpp, openai, qwen, openrouter. Local vision models:
        # Ollama qwen3.5 / gemma4; llama-server needs the model's --mmproj file.
        self.declare_parameter('provider', 'gemini')
        self.declare_parameter('model', '')          # '' = the client's default
        self.declare_parameter('base_url', '')       # '' = the client's default server
        self.declare_parameter('think', 'auto')      # reasoning of Qwen 3.x / Gemma 4: auto | on | off
        self.declare_parameter('default_prompt', 'Describe the scene in front of the robot. Be concise.')
        self.declare_parameter('api_key', '')

        self.image_topic = self.get_parameter('image_topic').value
        self.interval = self.get_parameter('analysis_interval').value
        self.provider = self.get_parameter('provider').value
        self.model_name = self.get_parameter('model').value
        self.default_prompt = self.get_parameter('default_prompt').value
        
        # API key: the parameter, else the provider's environment variable (see llm_client_factory)
        self.api_key = self.get_parameter('api_key').value
        
        # Initialize LLM Client
        try:
            self.llm_client = llm_client_factory(
                self.provider, 
                api_key=self.api_key,
                model=self.model_name,
                host=self.get_parameter('base_url').value,
                think=parse_think(self.get_parameter('think').value),
            )
            self.get_logger().info(f"VLM Client initialized: {self.provider} ({self.llm_client.get_model_name()})")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize VLM client: {e}")
            return

        # ROS Interfaces
        self.subscription = self.create_subscription(Image, self.image_topic, self.image_callback, 10)
        self.trigger_sub = self.create_subscription(String, '~/trigger', self.trigger_callback, 10)
        self.publisher_ = self.create_publisher(String, '/vlm/scene_description', 10)
        self.bridge = CvBridge()

        # State
        self.latest_image = None
        self.lock = threading.Lock()
        self.request_lock = threading.Lock()   # one VLM request at a time

        # Timer for periodic analysis
        if self.interval > 0:
            self.timer = self.create_timer(self.interval, self.timer_callback)
            self.get_logger().info(f"VLM Observer periodic analysis every {self.interval}s")

        self.get_logger().info(f"VLM Observer started. Listening on {self.image_topic}")

    def image_callback(self, msg):
        with self.lock:
            self.latest_image = msg

    def trigger_callback(self, msg):
        """Handle manual trigger with optional custom prompt."""
        prompt = msg.data if msg.data else self.default_prompt
        self.get_logger().info(f"Manual VLM trigger received with prompt: '{prompt}'")
        self._request_analysis(prompt)

    def timer_callback(self):
        """Handle periodic analysis."""
        self._request_analysis(self.default_prompt)

    @property
    def is_processing(self):
        return self.request_lock.locked()

    def _request_analysis(self, prompt):
        with self.lock:
            image_msg = self.latest_image
        if image_msg is None:
            self.get_logger().debug("No image received yet.")
            return

        # Taken here, before the thread starts: a timer tick and a manual trigger right after
        # each other used to start two VLM requests (the flag was set inside the thread).
        if not self.request_lock.acquire(blocking=False):
            self.get_logger().warning("Skipping analysis: Previous request still processing.",
                                      throttle_duration_sec=10.0)
            return
        try:
            threading.Thread(target=self._run_request, args=(image_msg, prompt), daemon=True).start()
        except BaseException:
            self.request_lock.release()
            raise

    def _run_request(self, msg, prompt):
        try:
            self.process_image(msg, prompt)
        finally:
            self.request_lock.release()

    def process_image(self, msg, prompt):
        try:
            # Convert and compress
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            success, encoded_img = cv2.imencode('.jpg', cv_image, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if not success:
                self.get_logger().error("Failed to encode image to JPEG")
                return
            
            image_bytes = encoded_img.tobytes()

            # Call VLM
            self.get_logger().info("Sending image to VLM...")
            response, _ = self.llm_client.generate(prompt, media_data=image_bytes, mime_type='image/jpeg')

            self.get_logger().info(f"VLM Response: {response}")

            # Publish result
            result_msg = String()
            result_msg.data = response
            self.publisher_.publish(result_msg)

        except Exception as e:
            self.get_logger().error(f"Error during VLM processing: {e}")

def main(args=None):
    return run_node(VLMObserverNode, args)

if __name__ == '__main__':
    main()