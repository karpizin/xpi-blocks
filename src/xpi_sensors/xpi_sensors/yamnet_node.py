from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import String
import numpy as np
import sounddevice as sd
import tflite_runtime.interpreter as tflite
import urllib.request
import os
import json
import csv
import hashlib
import zipfile
from xpi_commons.run import run_node

# Google's YAMNet audio classifier (MediaPipe model zoo), version 1 pinned: 16 kHz float32
# waveform of 15600 samples in, [1, 521] AudioSet scores out; the label list is packed inside
# the model file. Apache-2.0. (The node used to fetch an unofficial copy without a check.)
MODEL_URL = ('https://storage.googleapis.com/mediapipe-models/audio_classifier/yamnet/'
             'float32/1/yamnet.tflite')
MODEL_SHA256 = '4d8b4a53282dc83ef04e3e7dbc4fbc98082e34e44ed798e16c3a0cdd4c584faf'
LABELS_IN_MODEL = 'yamnet_label_list.txt'


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def labels_from_model(model_path):
    """The class names packed in the model (TFLite metadata keeps them in a zip at the end)."""
    try:
        with zipfile.ZipFile(model_path) as z:
            text = z.read(LABELS_IN_MODEL).decode('utf-8')
    except (zipfile.BadZipFile, KeyError):
        return None
    return [line.strip() for line in text.splitlines() if line.strip()]

class YamnetNode(SensorNode):
    DIAGNOSTICS_EVENT_DRIVEN = True   # publishes only on change / detection

    def __init__(self):
        super().__init__('yamnet_node')
        
        # Parameters
        self.declare_parameter('device_index', -1)
        self.declare_parameter('threshold', 0.3)
        self.declare_parameter('model_path', '~/.cache/xpi/yamnet.tflite')  # downloaded if missing
        self.declare_parameter('model_url', MODEL_URL)
        # '' = do not check (your own model); a mismatch stops the node
        self.declare_parameter('model_sha256', MODEL_SHA256)
        
        self.threshold = self.get_parameter('threshold').value
        device = self.get_parameter('device_index').value
        if device == -1:
            device = None
        
        # Model setup
        # In the user's cache, not the working directory (the container runs as a user that
        # cannot write the workspace).
        model_path = os.path.expanduser(self.get_parameter('model_path').value)
        os.makedirs(os.path.dirname(model_path) or '.', exist_ok=True)
        self.ensure_model(model_path, self.get_parameter('model_url').value,
                          self.get_parameter('model_sha256').value.strip().lower())

        # Initialize TFLite
        self.interpreter = tflite.Interpreter(model_path=model_path)
        self.interpreter.allocate_tensors()

        self.input_details = self.interpreter.get_input_details()
        self.output_details = self.interpreter.get_output_details()

        # Labels: packed in the official model; for another model a yamnet_class_map.csv
        # (index, mid, display_name) next to it
        self.classes = labels_from_model(model_path)
        if self.classes is None:
            class_map_path = os.path.join(os.path.dirname(model_path) or '.', 'yamnet_class_map.csv')
            if not os.path.exists(class_map_path):
                raise ValueError(f'{model_path} has no packed labels and there is no '
                                 f'{class_map_path} next to it')
            with open(class_map_path, 'r') as f:
                self.classes = [row['display_name'] for row in csv.DictReader(f)]

        # Publishers
        self.det_pub = self.create_publisher(String, '~/detections', 10)
        self.raw_pub = self.create_publisher(String, '~/raw_detections', 10)

        # Audio Stream
        self.stream = None
        self.fs = 16000 # YAMNet expects 16kHz
        self.block_size = 15600 # Approx 0.975s required by YAMNet
        
        try:
            self.stream = sd.InputStream(
                device=device,
                channels=1,
                samplerate=self.fs,
                blocksize=self.block_size,
                callback=self.audio_callback
            )
            self.stream.start()
            self.get_logger().info(f"YAMNet started on {device if device else 'default'} (16kHz)")
        except Exception as e:
            self.get_logger().error(f"Audio error: {e}")

    def ensure_model(self, model_path, url, expected_sha256):
        """Downloads the model if missing; checks its SHA-256 (also of a file already there)."""
        if not os.path.exists(model_path):
            self.get_logger().info(f"Downloading the YAMNet model from {url} ...")
            partial = model_path + '.part'
            try:
                urllib.request.urlretrieve(url, partial)
                if expected_sha256 and sha256_of(partial) != expected_sha256:
                    raise ValueError(f'the file from {url} does not have the expected SHA-256 '
                                     f'{expected_sha256}: not used')
                os.replace(partial, model_path)       # only a checked, complete file gets the name
            finally:
                if os.path.exists(partial):
                    os.remove(partial)
        elif expected_sha256 and sha256_of(model_path) != expected_sha256:
            raise ValueError(
                f'{model_path} is not the expected YAMNet model (SHA-256 differs; an older '
                f'download from an unofficial copy?). Delete it to download the official one, '
                f"or start with model_sha256:='' to use your own model.")

    def audio_callback(self, indata, frames, time, status):
        # YAMNet expects float32 in [-1, 1]
        waveform = indata.flatten().astype(np.float32)
        
        self.interpreter.set_tensor(self.input_details[0]['index'], waveform)
        self.interpreter.invoke()
        
        scores = self.interpreter.get_tensor(self.output_details[0]['index'])[0]
        
        # Get top 3
        top_indices = np.argsort(scores)[-3:][::-1]
        results = []
        
        for idx in top_indices:
            if idx >= len(self.classes):     # a class map shorter than the model's output
                continue
            if scores[idx] > self.threshold:
                results.append({
                    "class": self.classes[idx],
                    "score": float(scores[idx])
                })

        if results:
            # Publish top result
            msg = String()
            msg.data = results[0]['class']
            self.det_pub.publish(msg)
            
            # Publish all results
            raw_msg = String()
            raw_msg.data = json.dumps(results)
            self.raw_pub.publish(raw_msg)
            
            self.get_logger().debug(f"Detected: {results[0]['class']} ({results[0]['score']:.2f})")

def main(args=None):
    # the stream is None when the audio device could not be opened
    return run_node(YamnetNode, args, cleanup=lambda node: node.stream and node.stream.stop())

if __name__ == '__main__':
    main()
