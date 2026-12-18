# -*- coding: utf-8 -*-
# Hand detection with Google's MediaPipe Gesture Recognizer for the CameraInterface. It finds up to two hands,
# with 21 landmarks each (wrist, and four points along every finger), and recognises seven hand signs
# (open palm, fist, pointing up, thumbs up, thumbs down, victory, I love you). It works close up, when only a
# hand is in the picture, which detect_pose can't do. Like detect_pose, the network runs in its own background
# thread on the newest frame and detect() picks up its latest result.
#
# 'left' and 'right' are the PERSON's own left and right hand, like detect_pose. MediaPipe labels hands as if
# the picture were mirrored (a selfie camera), so its labels are swapped here for the robot's unmirrored camera.
#
# The model is Hiwonder's copy of gesture_recognizer.task (in their mediapipe_example). A path to another
# .task file can be passed to load().

import os, time, math, threading
import cv2
import numpy as np

from .base import Detector, keep_or_expire
from .detect_pose import import_mediapipe

HAND_MODEL_PATH = '/home/ubuntu/ros2_ws/src/example/example/mediapipe_example/model/gesture_recognizer.task'

# The 21 landmarks, in MediaPipe's order
LANDMARK_NAMES = [
    'wrist', 'thumb_cmc', 'thumb_mcp', 'thumb_ip', 'thumb_tip',
    'index_mcp', 'index_pip', 'index_dip', 'index_tip',
    'middle_mcp', 'middle_pip', 'middle_dip', 'middle_tip',
    'ring_mcp', 'ring_pip', 'ring_dip', 'ring_tip',
    'pinky_mcp', 'pinky_pip', 'pinky_dip', 'pinky_tip']

# Lines drawn between landmarks to make the hand's skeleton
SKELETON = [('wrist', 'thumb_cmc'), ('thumb_cmc', 'thumb_mcp'), ('thumb_mcp', 'thumb_ip'), ('thumb_ip', 'thumb_tip'),
            ('wrist', 'index_mcp'), ('index_mcp', 'middle_mcp'), ('middle_mcp', 'ring_mcp'), ('ring_mcp', 'pinky_mcp'),
            ('wrist', 'pinky_mcp')]
for _finger in ('index', 'middle', 'ring', 'pinky'):
    SKELETON += [(f'{_finger}_mcp', f'{_finger}_pip'), (f'{_finger}_pip', f'{_finger}_dip'), (f'{_finger}_dip', f'{_finger}_tip')]

# MediaPipe's gesture names -> the names used here
MODEL_GESTURES = {'Open_Palm': 'open_palm', 'Closed_Fist': 'fist', 'Pointing_Up': 'pointing_up',
                  'Thumb_Up': 'thumbs_up', 'Thumb_Down': 'thumbs_down', 'Victory': 'victory', 'ILoveYou': 'i_love_you'}
GESTURES = list(MODEL_GESTURES.values())


class HandDetector(Detector):
    name = 'detect_hand'

    def __init__(self, camera):
        super().__init__(camera)
        self.recognizer = None
        self.model_path = None
        self.num_hands = 2                # Most hands to look for
        self.confidence_level = 0.6       # Minimum score (0-1) to find a hand
        self.gesture_confidence = 0.6     # Minimum score (0-1) to report a hand's gesture
        self.watch_gestures = list(GESTURES) # Gestures to report (see GESTURES). Hands are always found.
        self.framerate = 0.0
        self.model_lock = threading.Lock()
        self._mp = None
        self._result = None
        self._last_timestamp = 0
        self._gesture_times = {}  # gesture -> when it was last seen, so gestures are sticky

    def prepare(self):
        """Loads the model the first time the detector is turned on."""
        return self.recognizer is not None or self.load()

    def load(self, model_path=None, num_hands=None, confidence=None):
        """
        Loads the MediaPipe gesture recognizer (again, if the settings change).

        Args:
            model_path (str, optional): Path to a gesture_recognizer .task file. Defaults to Hiwonder's copy.
            num_hands (int, optional): Most hands to look for. Defaults to self.num_hands (2).
            confidence (float, optional): Minimum score (0-1) to find a hand. Defaults to self.confidence_level.

        Returns:
            bool: True if the model is ready.
        """
        model_path = model_path or self.model_path or HAND_MODEL_PATH
        if num_hands is not None:
            self.num_hands = int(num_hands)
        if confidence is not None:
            self.confidence_level = confidence
        if not os.path.exists(model_path):
            self.logger.error(f"Hand model not found: {model_path}")
            return False
        try:
            mp = import_mediapipe()
            from mediapipe.tasks import python as mp_tasks
            from mediapipe.tasks.python import vision
            options = vision.GestureRecognizerOptions(
                base_options=mp_tasks.BaseOptions(model_asset_path=model_path),
                running_mode=vision.RunningMode.VIDEO, # Tracks hands between frames: faster and steadier
                num_hands=self.num_hands,
                min_hand_detection_confidence=self.confidence_level,
                min_hand_presence_confidence=self.confidence_level,
                min_tracking_confidence=self.confidence_level)
            recognizer = vision.GestureRecognizer.create_from_options(options)
        except Exception as e:
            self.logger.error(f"Failed to load hand model {model_path}: {e}")
            return False

        with self.model_lock:
            old, self.recognizer = self.recognizer, recognizer
            self._mp, self.model_path = mp, model_path
            self._last_timestamp = 0
        if old is not None:
            old.close()
        self._result = None
        return True

    def clear(self):
        """Removes the hand model from memory."""
        with self.model_lock:
            old, self.recognizer = self.recognizer, None
        if old is not None:
            old.close()
        self._result = None

    def background_loop(self):
        """Runs the gesture recognizer on the newest frame whenever 'detect_hand' is active."""
        camera = self.camera
        last_frame_id = -1
        while camera.status == "Running":
            with camera.detector_lock:
                active = self.name in camera.active_detectors
            if camera.paused or not active or self.recognizer is None:
                time.sleep(0.05)
                continue
            with camera.frame_lock:
                bgr, frame_id = camera.rgb_frame, camera.rgb_frame_id
            if bgr is None or frame_id == last_frame_id or not self.due(frame_id): # wait for its turn (see CameraInterface.detector_turn)
                time.sleep(0.01)
                continue
            last_frame_id = frame_id

            starttime = time.time()
            try:
                with self.model_lock:
                    if self.recognizer is None:
                        continue
                    # VIDEO mode needs timestamps that always go up
                    timestamp = max(int(time.monotonic() * 1000), self._last_timestamp + 1)
                    self._last_timestamp = timestamp
                    rgb = np.ascontiguousarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)) # MediaPipe takes RGB
                    image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
                    result = self.recognizer.recognize_for_video(image, timestamp)
                hands = [self._read_hand(landmarks, result.handedness[i] if i < len(result.handedness) else [],
                                         result.gestures[i] if i < len(result.gestures) else [],
                                         bgr.shape[1], bgr.shape[0])
                         for i, landmarks in enumerate(result.hand_landmarks)]
            except Exception as e:
                self.logger.error(f"Hand detection failed: {e}")
                time.sleep(1)
                continue
            elapsed = time.time() - starttime
            self.framerate = round(1 / elapsed, 1) if elapsed > 0 else 0.0
            hands.sort(key=lambda h: h['size'], reverse=True) # Nearest (biggest) hand first
            gestures = [h['gesture'] for h in hands if h['gesture']]
            self._result = {'found': bool(hands), 'hands': hands, 'gestures': list(dict.fromkeys(gestures)),
                            'time': time.time()}

    def _read_hand(self, landmarks, handedness, gestures, width, height):
        """Turns one hand's normalised MediaPipe landmarks, handedness and gesture into the hand dict (see detect)."""
        points = {name: [int(round(lm.x * width)), int(round(lm.y * height))] for name, lm in zip(LANDMARK_NAMES, landmarks)}

        xs = [min(max(p[0], 0), width - 1) for p in points.values()]
        ys = [min(max(p[1], 0), height - 1) for p in points.values()]
        x, y = min(xs), min(ys)
        w, h = max(1, max(xs) - x), max(1, max(ys) - y)

        side, side_score = None, 0.0
        if handedness:
            # MediaPipe assumes a mirrored picture, so its 'Left' is the person's right hand on an unmirrored camera
            side = {'Left': 'right', 'Right': 'left'}.get(handedness[0].category_name)
            side_score = round(float(handedness[0].score), 2)

        gesture, gesture_score = None, 0.0
        if gestures:
            best = gestures[0]
            name = MODEL_GESTURES.get(best.category_name) # 'None' (no sign) isn't in MODEL_GESTURES
            if name and best.score >= self.gesture_confidence and name in self.watch_gestures:
                gesture, gesture_score = name, round(float(best.score), 2)

        # Palm size: wrist to the middle finger's knuckle, used to scale the pinch distance
        palm = max(1.0, math.dist(points['wrist'], points['middle_mcp']))
        return {'side': side, 'side_score': side_score,
                'gesture': gesture, 'gesture_score': gesture_score,
                'rect': [x, y, w, h],
                'centre': [x + w // 2, y + h // 2],
                'size': round(max(w, h) / height, 2), # Fraction of the picture's height - bigger means closer
                'fingers': self._fingers_up(points),
                'pinch': round(min(1.0, math.dist(points['thumb_tip'], points['index_tip']) / palm), 2),
                'landmarks': points}

    @staticmethod
    def _fingers_up(points):
        """
        The fingers that are stretched out, e.g. ['thumb', 'index']. A finger is out when its tip is further from
        the wrist than its middle joint (works whichever way the hand is turned).
        """
        wrist = points['wrist']
        def further(tip, joint):
            return math.dist(points[tip], wrist) > math.dist(points[joint], wrist) * 1.1
        up = []
        # The thumb bends sideways, so compare its tip with the index knuckle instead of the wrist
        if math.dist(points['thumb_tip'], points['index_mcp']) > math.dist(points['thumb_ip'], points['index_mcp']) * 1.1:
            up.append('thumb')
        for finger in ('index', 'middle', 'ring', 'pinky'):
            if further(f'{finger}_tip', f'{finger}_pip'):
                up.append(finger)
        return up

    def detect(self, rgb, depth, previous, now):
        """
        Returns:
            dict: 'found', 'time', 'hands' and 'gestures', or None until the model has produced its first result.
                  'hands' is a list, nearest (biggest) first. Each hand is
                  {'side' ('left' / 'right', the person's own hand, or None), 'side_score' (0-1),
                   'gesture' (one of GESTURES, or None), 'gesture_score' (0-1),
                   'rect' [x, y, width, height] (top-left corner), 'centre' [x, y],
                   'size' (the hand's height or width as a fraction of the picture's height, bigger = closer),
                   'fingers' (the fingers stretched out, e.g. ['thumb', 'index']),
                   'pinch' (thumb tip to index tip, 0 = touching, about 1 = wide open - handy for the claw),
                   'landmarks' {name: [x, y]} (see LANDMARK_NAMES), 'distance' (mm, with a depth picture)}.
                  'gestures' at the top is every gesture seen on any hand, e.g. ['thumbs_up']. These are sticky:
                  each one stays for the camera's expire time after it was last seen (the ones in 'hands' aren't).
        """
        result = self._result
        if result is None:
            return None
        if self.is_stale(result, now): # The model has stopped producing results
            result = {'found': False, 'hands': [], 'gestures': [], 'time': now}
        data = keep_or_expire(previous, result, now, self.expire_time)

        for gesture in result['gestures']:
            self._gesture_times[gesture] = max(self._gesture_times.get(gesture, 0), result['time'])
        gestures = [g for g in GESTURES if g in self.watch_gestures and (g in result['gestures']
                    or now - self._gesture_times.get(g, 0) < self.expire_time)]
        data = dict(data, gestures=gestures, found=data['found'] or bool(gestures))
        if depth is not None:
            for hand in data.get('hands', []):
                x, y, w, h = hand['rect']
                hand['distance'] = self.camera.get_distance_at(x + w // 2, y + h // 2, radius=max(3, min(w, h) // 6), depth=depth)
        return data

    def draw(self, frame, data):
        for hand in data.get('hands', []):
            points = hand['landmarks']
            for a, b in SKELETON:
                cv2.line(frame, tuple(points[a]), tuple(points[b]), (255, 255, 255), 2)
            for x, y in points.values():
                cv2.circle(frame, (x, y), 3, (0, 0, 255), -1)
            x, y, w, h = hand['rect']
            cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 160, 0), 1)
            label = f"{hand['side'] or ''} {(hand['gesture'] or '').replace('_', ' ')}".strip() or "hand"
            if hand.get('distance') is not None:
                label += f" {hand['distance']}mm"
            cv2.putText(frame, label, (x, max(10, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 160, 0), 1)

    def describe(self, data):
        if self.recognizer is None:
            return "Hand: no model loaded"
        hands = data.get('hands', [])
        text = f"Hand ({self.framerate} fps): {len(hands)} hands"
        if data.get('gestures'):
            text += " - " + ", ".join(data['gestures'])
        return text

    def reset(self):
        self._result = None
        self._gesture_times = {}
