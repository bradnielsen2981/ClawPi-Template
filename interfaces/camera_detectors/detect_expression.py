# -*- coding: utf-8 -*-
# Face expression detection with Google's MediaPipe Face Landmarker for the CameraInterface. It finds a face's
# 478 landmarks and 52 'blendshape' scores (how much each face muscle movement is happening, 0-1: smiling,
# blinking, jaw open, eyebrows raised...) and turns them into simple expressions (smile, wink, mouth open, head
# turned...). It works best within about 2 m. Like detect_pose, the network runs in its own background thread on
# the newest frame and detect() picks up its latest result.
#
# 'left' and 'right' are the PERSON's own left and right, like detect_pose and detect_hand: when they face the
# robot, their left eye is on the right of the picture. Sides are worked out from where things are in the
# picture, not from MediaPipe's left/right names, so they're right for the robot's unmirrored camera.
#
# The model is Hiwonder's copy of face_landmarker_v2_with_blendshapes.task (in their mediapipe_example).
# A path to another .task file can be passed to load().

import os, time, math, threading
import cv2
import numpy as np

from .base import Detector, keep_or_expire
from .detect_pose import import_mediapipe

EXPRESSION_MODEL_PATH = '/home/ubuntu/ros2_ws/src/example/example/mediapipe_example/model/face_landmarker_v2_with_blendshapes.task'

# A few of the 478 landmarks, by index in MediaPipe's face mesh. 'eye_a' is the eye on the left of the picture
# for a face looking at the camera, 'eye_b' the one on the right.
KEYPOINTS = {'nose': 1, 'chin': 152, 'forehead': 10, 'mouth_left': 61, 'mouth_right': 291,
             'mouth_top': 13, 'mouth_bottom': 14, 'cheek_a': 234, 'cheek_b': 454,
             'eye_a_outer': 33, 'eye_a_inner': 133, 'eye_a_top': 159, 'eye_a_bottom': 145,
             'eye_b_outer': 263, 'eye_b_inner': 362, 'eye_b_top': 386, 'eye_b_bottom': 374}

EXPRESSIONS = ['smile', 'mouth_open', 'eyes_closed', 'left_wink', 'right_wink', 'eyebrows_up', 'pucker',
               'head_left', 'head_right']

# Blendshape scores (0-1) an expression needs. Raise one if it triggers too easily, lower it if it's missed.
THRESHOLDS = {'smile': 0.5,        # mouthSmileLeft / Right, averaged
              'mouth_open': 0.4,   # jawOpen
              'eye_closed': 0.5,   # eyeBlinkLeft / Right: an eye counts as closed above this...
              'eye_open': 0.3,     # ...and as open below this (a wink is one closed, one open)
              'eyebrows_up': 0.5,  # browInnerUp
              'pucker': 0.6,       # mouthPucker (a kiss)
              'head_turn': 0.25}   # head turn (see _read_face): -1 to 1, 0 = looking straight at the camera


class ExpressionDetector(Detector):
    name = 'detect_expression'

    def __init__(self, camera):
        super().__init__(camera)
        self.landmarker = None
        self.model_path = None
        self.num_faces = 1                # Most faces to look for. One is fastest.
        self.confidence_level = 0.5       # Minimum score (0-1) to find a face
        self.thresholds = dict(THRESHOLDS)
        self.watch_expressions = list(EXPRESSIONS) # Expressions to report (see EXPRESSIONS). Faces are always found.
        self.framerate = 0.0
        self.model_lock = threading.Lock()
        self._mp = None
        self._result = None
        self._last_timestamp = 0
        self._expression_times = {}  # expression -> when it was last seen, so expressions are sticky

    def prepare(self):
        """Loads the model the first time the detector is turned on."""
        return self.landmarker is not None or self.load()

    def load(self, model_path=None, num_faces=None, confidence=None):
        """
        Loads the MediaPipe face landmarker (again, if the settings change).

        Args:
            model_path (str, optional): Path to a face_landmarker .task file with blendshapes. Defaults to Hiwonder's copy.
            num_faces (int, optional): Most faces to look for. Defaults to self.num_faces (1).
            confidence (float, optional): Minimum score (0-1) to find a face. Defaults to self.confidence_level.

        Returns:
            bool: True if the model is ready.
        """
        model_path = model_path or self.model_path or EXPRESSION_MODEL_PATH
        if num_faces is not None:
            self.num_faces = int(num_faces)
        if confidence is not None:
            self.confidence_level = confidence
        if not os.path.exists(model_path):
            self.logger.error(f"Face expression model not found: {model_path}")
            return False
        try:
            mp = import_mediapipe()
            from mediapipe.tasks import python as mp_tasks
            from mediapipe.tasks.python import vision
            options = vision.FaceLandmarkerOptions(
                base_options=mp_tasks.BaseOptions(model_asset_path=model_path),
                running_mode=vision.RunningMode.VIDEO, # Tracks faces between frames: faster and steadier
                num_faces=self.num_faces,
                output_face_blendshapes=True,
                min_face_detection_confidence=self.confidence_level,
                min_face_presence_confidence=self.confidence_level,
                min_tracking_confidence=self.confidence_level)
            landmarker = vision.FaceLandmarker.create_from_options(options)
        except Exception as e:
            self.logger.error(f"Failed to load face expression model {model_path}: {e}")
            return False

        with self.model_lock:
            old, self.landmarker = self.landmarker, landmarker
            self._mp, self.model_path = mp, model_path
            self._last_timestamp = 0
        if old is not None:
            old.close()
        self._result = None
        return True

    def clear(self):
        """Removes the face expression model from memory."""
        with self.model_lock:
            old, self.landmarker = self.landmarker, None
        if old is not None:
            old.close()
        self._result = None

    def background_loop(self):
        """Runs the face landmarker on the newest frame whenever 'detect_expression' is active."""
        camera = self.camera
        last_frame_id = -1
        while camera.status == "Running":
            with camera.detector_lock:
                active = self.name in camera.active_detectors
            if camera.paused or not active or self.landmarker is None:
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
                    if self.landmarker is None:
                        continue
                    # VIDEO mode needs timestamps that always go up
                    timestamp = max(int(time.monotonic() * 1000), self._last_timestamp + 1)
                    self._last_timestamp = timestamp
                    rgb = np.ascontiguousarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)) # MediaPipe takes RGB
                    image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
                    result = self.landmarker.detect_for_video(image, timestamp)
                faces = [self._read_face(landmarks, result.face_blendshapes[i] if i < len(result.face_blendshapes) else [],
                                         bgr.shape[1], bgr.shape[0])
                         for i, landmarks in enumerate(result.face_landmarks)]
            except Exception as e:
                self.logger.error(f"Face expression detection failed: {e}")
                time.sleep(1)
                continue
            elapsed = time.time() - starttime
            self.framerate = round(1 / elapsed, 1) if elapsed > 0 else 0.0
            faces.sort(key=lambda f: f['size'], reverse=True) # Nearest (biggest) face first
            self._result = {'found': bool(faces), 'faces': faces,
                            'expressions': faces[0]['expressions'] if faces else [], 'time': time.time()}

    def _read_face(self, landmarks, blendshapes, width, height):
        """Turns one face's normalised landmarks and blendshapes into the face dict (see detect)."""
        xs = [min(max(lm.x * width, 0), width - 1) for lm in landmarks]
        ys = [min(max(lm.y * height, 0), height - 1) for lm in landmarks]
        x, y = int(min(xs)), int(min(ys))
        w, h = max(1, int(max(xs)) - x), max(1, int(max(ys)) - y)
        points = {name: [int(round(landmarks[i].x * width)), int(round(landmarks[i].y * height))]
                  for name, i in KEYPOINTS.items()}
        scores = {b.category_name: round(float(b.score), 2) for b in blendshapes}

        # Head turn: where the nose sits between the two sides of the face, -1 (far left of the picture) to 1.
        # A person turning to their own left moves their nose towards the right of the picture.
        (ax, _), (bx, _) = points['cheek_a'], points['cheek_b']
        left_x, right_x = min(ax, bx), max(ax, bx)
        turn = 0.0
        if right_x - left_x > 1:
            turn = (points['nose'][0] - (left_x + right_x) / 2) / ((right_x - left_x) / 2)
        # Head tilt: the angle of the line between the outer eye corners, in degrees (+ = towards the person's left shoulder)
        (ex1, ey1), (ex2, ey2) = sorted([points['eye_a_outer'], points['eye_b_outer']])
        tilt = math.degrees(math.atan2(ey2 - ey1, ex2 - ex1))

        return {'rect': [x, y, w, h],
                'centre': [x + w // 2, y + h // 2],
                'size': round(h / height, 2),  # Fraction of the picture's height - bigger means closer
                'head_turn': round(max(-1.0, min(1.0, turn)), 2),  # + = turned to the person's own left
                'head_tilt': round(tilt, 1),
                'expressions': [e for e in self._expressions(points, scores, turn) if e in self.watch_expressions],
                'keypoints': points,
                'blendshapes': scores}

    def _expressions(self, points, scores, turn):
        """Works out simple expressions from the blendshape scores (see THRESHOLDS)."""
        t = self.thresholds
        def score(*names):
            return sum(scores.get(n, 0.0) for n in names) / len(names)

        found = []
        if score('mouthSmileLeft', 'mouthSmileRight') > t['smile']:
            found.append('smile')
        if score('jawOpen') > t['mouth_open']:
            found.append('mouth_open')
        if score('browInnerUp') > t['eyebrows_up']:
            found.append('eyebrows_up')
        if score('mouthPucker') > t['pucker']:
            found.append('pucker')

        blinks = sorted([scores.get('eyeBlinkLeft', 0.0), scores.get('eyeBlinkRight', 0.0)])
        if blinks[0] > t['eye_closed']:
            found.append('eyes_closed')
        elif blinks[1] > t['eye_closed'] and blinks[0] < t['eye_open']:
            # One eye shut: say which from the picture (how open each eye's lids are), not from the blendshape names
            def openness(eye):
                corner = math.dist(points[f'{eye}_outer'], points[f'{eye}_inner'])
                return math.dist(points[f'{eye}_top'], points[f'{eye}_bottom']) / max(1.0, corner)
            shut = 'eye_a' if openness('eye_a') < openness('eye_b') else 'eye_b'
            # The eye on the right of the picture is the person's own left eye
            on_right = points[f'{shut}_outer'][0] > points['nose'][0]
            found.append('left_wink' if on_right else 'right_wink')

        if turn > t['head_turn']:
            found.append('head_left')
        elif turn < -t['head_turn']:
            found.append('head_right')
        return found

    def detect(self, rgb, depth, previous, now):
        """
        Returns:
            dict: 'found', 'time', 'faces' and 'expressions', or None until the model has produced its first result.
                  'faces' is a list, nearest (biggest) first. Each face is
                  {'rect' [x, y, width, height] (top-left corner), 'centre' [x, y],
                   'size' (height as a fraction of the picture, bigger = closer),
                   'expressions' (list, see EXPRESSIONS), 'head_turn' (-1 to 1, + = turned to the person's own left),
                   'head_tilt' (degrees, + = towards the person's left shoulder),
                   'keypoints' {name: [x, y]} (see KEYPOINTS), 'blendshapes' {name: score 0-1} (all 52 of
                   MediaPipe's, e.g. 'mouthSmileLeft', 'jawOpen', 'eyeBlinkRight'), 'distance' (mm, with a depth picture)}.
                  'expressions' at the top is the nearest face's expressions, e.g. ['smile']. These are sticky:
                  each one stays for the camera's expire time after it was last seen (the ones in 'faces' aren't).
        """
        result = self._result
        if result is None:
            return None
        if self.is_stale(result, now): # The model has stopped producing results
            result = {'found': False, 'faces': [], 'expressions': [], 'time': now}
        data = keep_or_expire(previous, result, now, self.expire_time)

        for expression in result['expressions']:
            self._expression_times[expression] = max(self._expression_times.get(expression, 0), result['time'])
        expressions = [e for e in EXPRESSIONS if e in self.watch_expressions and (e in result['expressions']
                       or now - self._expression_times.get(e, 0) < self.expire_time)]
        data = dict(data, expressions=expressions, found=data['found'] or bool(expressions))
        if depth is not None:
            for face in data.get('faces', []):
                x, y, w, h = face['rect']
                face['distance'] = self.camera.get_distance_at(x + w // 2, y + h // 2, radius=max(3, min(w, h) // 6), depth=depth)
        return data

    def draw(self, frame, data):
        for face in data.get('faces', []):
            for px, py in face['keypoints'].values():
                cv2.circle(frame, (px, py), 2, (0, 255, 255), -1)
            x, y, w, h = face['rect']
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 200, 255), 1)
            label = ", ".join(e.replace('_', ' ') for e in face['expressions']) or "face"
            if face.get('distance') is not None:
                label += f" {face['distance']}mm"
            cv2.putText(frame, label, (x, max(10, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

    def describe(self, data):
        if self.landmarker is None:
            return "Expression: no model loaded"
        faces = data.get('faces', [])
        text = f"Expression ({self.framerate} fps): {len(faces)} faces"
        if data.get('expressions'):
            text += " - " + ", ".join(data['expressions'])
        return text

    def reset(self):
        self._result = None
        self._expression_times = {}
