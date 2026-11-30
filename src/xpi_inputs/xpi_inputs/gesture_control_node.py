#!/usr/bin/env python3
"""Hand-gesture control from a camera, with MediaPipe Hand Landmarker (Tasks API).

The legacy ``mp.solutions.hands`` API was removed in MediaPipe 0.10.30; the Tasks API exists
in every release this project supports (0.10.9 and later) and needs a model file
(``hand_landmarker.task``, built into the Docker image at /opt/xpi/models).
"""
import os
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Image, Joy
from std_msgs.msg import String

MODEL_URL = ('https://storage.googleapis.com/mediapipe-models/hand_landmarker/'
             'hand_landmarker/float16/1/hand_landmarker.task')
DEFAULT_MODEL = '/opt/xpi/models/hand_landmarker.task'

# Landmark indices (MediaPipe hand model)
WRIST, THUMB_MCP, THUMB_TIP = 0, 2, 4
INDEX_MCP, INDEX_TIP, MIDDLE_MCP, MIDDLE_TIP = 5, 8, 9, 12
RING_MCP, RING_TIP, PINKY_MCP, PINKY_TIP = 13, 16, 17, 20

# Joy buttons, in this order (README: Joy Mode Mapping)
JOY_BUTTONS = ['FIST', 'OPEN', 'POINTING', 'THUMB_UP', 'SWIPE_LEFT', 'SWIPE_RIGHT']


def is_finger_up(lm, tip, mcp):
    """Tip farther from the wrist than the knuckle (2D, normalized image coordinates)."""
    w = lm[WRIST]
    d_tip = (lm[tip].x - w.x) ** 2 + (lm[tip].y - w.y) ** 2
    d_mcp = (lm[mcp].x - w.x) ** 2 + (lm[mcp].y - w.y) ** 2
    return d_tip > d_mcp


def classify(lm):
    """Static gesture of one hand: a list of 21 landmarks with .x and .y."""
    thumb = is_finger_up(lm, THUMB_TIP, THUMB_MCP)
    index = is_finger_up(lm, INDEX_TIP, INDEX_MCP)
    middle = is_finger_up(lm, MIDDLE_TIP, MIDDLE_MCP)
    ring = is_finger_up(lm, RING_TIP, RING_MCP)
    pinky = is_finger_up(lm, PINKY_TIP, PINKY_MCP)
    count = sum((thumb, index, middle, ring, pinky))
    if count == 0:
        return 'FIST'
    if count == 5:
        return 'OPEN'
    if index and not (middle or ring or pinky):
        return 'POINTING'
    if thumb and not (index or middle):
        return 'THUMB_UP'
    return 'UNKNOWN'


class HandDetector:
    """MediaPipe HandLandmarker in VIDEO mode (tracks between frames)."""

    def __init__(self, model_path, num_hands=2, min_detection_confidence=0.7,
                 min_tracking_confidence=0.5):
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions
        from mediapipe.tasks.python import vision
        self._mp = mp
        options = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=model_path),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=num_hands,
            min_hand_detection_confidence=min_detection_confidence,
            min_tracking_confidence=min_tracking_confidence)
        self._landmarker = vision.HandLandmarker.create_from_options(options)
        self._last_ts = -1

    def detect(self, rgb):
        """Landmark lists of the detected hands (most prominent first) for an RGB uint8 image."""
        # VIDEO mode needs strictly increasing timestamps
        ts = max(int(time.monotonic() * 1000), self._last_ts + 1)
        self._last_ts = ts
        image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB,
                               data=np.ascontiguousarray(rgb))
        return self._landmarker.detect_for_video(image, ts).hand_landmarks

    def close(self):
        self._landmarker.close()


def to_rgb(msg):
    """RGB array of a sensor_msgs/Image (rgb8 or bgr8); ValueError for other encodings."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f"unsupported image encoding '{msg.encoding}' (need rgb8 or bgr8)")
    img = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    img = img.reshape((msg.height, msg.step))[:, :msg.width * 3].reshape((msg.height, msg.width, 3))
    return img if msg.encoding == 'rgb8' else img[:, :, ::-1]


class GestureControlNode(Node):
    def __init__(self, detector=None):
        super().__init__('gesture_control_node')

        self.declare_parameter('mode', 'proportional')  # discrete, proportional, joy
        self.declare_parameter('scale_linear', 0.5)
        self.declare_parameter('scale_angular', 1.0)
        self.declare_parameter('activation_gesture', 'FIST')  # for proportional mode
        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('model_path', DEFAULT_MODEL)
        self.declare_parameter('min_detection_confidence', 0.7)
        self.declare_parameter('min_tracking_confidence', 0.5)

        self.mode = self.get_parameter('mode').value
        if self.mode not in ('proportional', 'discrete', 'joy'):
            raise ValueError(f"mode must be proportional, discrete or joy, not '{self.mode}'")
        self.scale_lin = self.get_parameter('scale_linear').value
        self.scale_ang = self.get_parameter('scale_angular').value
        self.activation_gesture = self.get_parameter('activation_gesture').value
        img_topic = self.get_parameter('image_topic').value

        if detector is None:
            model_path = os.path.expanduser(self.get_parameter('model_path').value)
            if not os.path.isfile(model_path):
                raise FileNotFoundError(
                    f'hand landmark model not found: {model_path}. Download it with\n'
                    f'  curl -fL -o {model_path} {MODEL_URL}\n'
                    'or set model_path.')
            detector = HandDetector(
                model_path,
                min_detection_confidence=self.get_parameter('min_detection_confidence').value,
                min_tracking_confidence=self.get_parameter('min_tracking_confidence').value)
        self.detector = detector

        self.history_x = deque(maxlen=10)  # hand X over the last frames, for swipes
        self.last_swipe_time = 0.0
        self.swipe_cooldown = 1.0  # s
        self.hand_visible = False
        self.last_error = 0.0

        # cmd_vel_mux input (blocks/actuators/cmd_vel_mux): the e-stop and the priorities apply
        self.pub_twist = self.create_publisher(Twist, 'cmd_vel/gesture', 10)
        self.pub_joy = self.create_publisher(Joy, '~/joy', 10)
        self.pub_gesture = self.create_publisher(String, '~/detected_gesture', 10)
        self.create_subscription(Image, img_topic, self.img_callback, 10)

        self.get_logger().info(f'Gesture control started. Mode: {self.mode}')

    def detect_dynamic_gesture(self):
        if len(self.history_x) < 5:
            return None
        now = time.monotonic()
        if now - self.last_swipe_time < self.swipe_cooldown:
            return None
        delta = self.history_x[-1] - self.history_x[0]
        threshold = 0.6  # 30 % of the frame width (X spans -1..1)
        if abs(delta) > threshold:
            self.last_swipe_time = now
            self.history_x.clear()
            return 'SWIPE_RIGHT' if delta > 0 else 'SWIPE_LEFT'
        return None

    def img_callback(self, msg):
        try:
            hands = self.detector.detect(to_rgb(msg))
        except Exception as e:  # bad frame or detector failure: stop, do not crash
            now = time.monotonic()
            if now - self.last_error > 5.0:
                self.last_error = now
                self.get_logger().error(f'Gesture processing error: {e}')
            hands = []
        self.process(hands)

    def process(self, hands):
        """Act on the landmarks of the detected hands (the first one controls)."""
        if not hands:
            self.history_x.clear()
            if self.hand_visible and self.mode != 'joy':
                self.pub_twist.publish(Twist())  # hand lost: stop once, then leave the mux input idle
            self.hand_visible = False
            self.pub_gesture.publish(String(data='NONE'))
            return
        self.hand_visible = True

        lm = hands[0]
        gesture = classify(lm)
        norm_x = (lm[MIDDLE_MCP].x - 0.5) * 2.0  # -1 (left) .. 1 (right)
        norm_y = (0.5 - lm[MIDDLE_MCP].y) * 2.0  # -1 (bottom) .. 1 (top)

        self.history_x.append(norm_x)
        swipe = self.detect_dynamic_gesture()
        if swipe:
            gesture = swipe
            self.get_logger().info(f'Dynamic gesture: {swipe}')

        if self.mode == 'joy':
            joy = Joy()
            joy.header.stamp = self.get_clock().now().to_msg()
            joy.axes = [float(norm_x), float(norm_y), 0.0, 0.0]
            joy.buttons = [int(gesture == name) for name in JOY_BUTTONS]
            self.pub_joy.publish(joy)
        else:
            cmd = Twist()
            if self.mode == 'proportional':
                if gesture == self.activation_gesture:  # deadman: move only while held
                    cmd.linear.x = norm_y * self.scale_lin
                    cmd.angular.z = -norm_x * self.scale_ang
            elif gesture == 'POINTING':
                cmd.linear.x = self.scale_lin
            elif gesture == 'FIST':
                cmd.linear.x = -self.scale_lin
            elif gesture == 'THUMB_UP':
                cmd.angular.z = self.scale_ang
            self.pub_twist.publish(cmd)

        self.pub_gesture.publish(String(data=gesture))

    def destroy_node(self):
        close = getattr(self.detector, 'close', None)
        if close:
            close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = GestureControlNode()
    except FileNotFoundError as e:
        rclpy.logging.get_logger('gesture_control_node').error(str(e))
        rclpy.try_shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
