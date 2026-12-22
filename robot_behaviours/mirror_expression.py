# -*- coding: utf-8 -*-
# A background behaviour: copies the expression of the person looking at the robot onto its LCD face.
#
#   Smile                 happy
#   Wink (either eye)     wink
#   Pucker (a kiss)       cute
#   Eyes closed for 3 s   sad
#
# It changes the face when an expression is newly seen, at most once every MIN_GAP seconds, and doesn't show the same
# one again until the person has stopped making it. It never uses the wheels, so it runs alongside anything else.
#
# The cost: it turns on the face expression model and leaves it on while it plays, which uses a lot of the Pi's CPU.
#
# Tuning: if an expression is missed or seen when it isn't there, set log_scores=True, make the faces at the robot,
# and read the scores in logs/robot.log. Then change THRESHOLDS in interfaces/camera_detectors/detect_expression.py.
import time

from .base import Behaviour

# Expression -> LCD face, most important first (a wink shows instead of a smile made at the same time)
FACES = {'left_wink': 'wink', 'right_wink': 'wink', 'pucker': 'cute', 'smile': 'happy', 'eyes_closed': 'sad'}
EYES_CLOSED_TIME = 3.0   # seconds the eyes have to stay closed for 'sad' (shorter is just a blink)
MIN_GAP = 2.0            # seconds between face changes
CONFIRM_LOOKS = 2        # looks in a row that must show it, so one odd picture doesn't change the face
CHECK_PERIOD = 0.1       # seconds between looks at the expression results
FRESH = 1.0              # seconds: older results count as nobody seen (the model has stopped)
SCORES_LOGGED = ('mouthSmileLeft', 'mouthSmileRight', 'eyeBlinkLeft', 'eyeBlinkRight', 'mouthPucker')
LOG_PERIOD = 1.0         # seconds between logged scores


class MirrorExpression(Behaviour):
    """Copies the face of the person looking at it: smiles back, winks back, and looks sad if they close their eyes."""
    name = 'mirror_expression'
    priority = 60
    uses_wheels = False

    def setup(self, log_scores=False):
        """
        Args:
            log_scores (bool): Write the nearest face's smile, blink and pucker scores to the log every second, to
                               help tune THRESHOLDS in detect_expression.py. Defaults to False.
        """
        self.log_scores = log_scores
        self.faces_shown = 0
        self._shown = None        # the expression being mirrored now, until the person stops making it
        self._changed_at = -MIN_GAP
        self._candidate, self._looks = None, 0
        self._closed_since = None
        self._looked = self._logged = 0
        self._wanted = None       # the expression act() is to show

    def begin(self):
        """Turns on the expression detector (the model can take a few seconds to load) and makes sure it reports
        the expressions used here."""
        camera = self.robot.CAMERA
        if camera.status != "Running":
            raise RuntimeError("the camera isn't running, so it can't see faces")
        camera.add_detector('detect_expression')
        watched = camera.detectors['detect_expression'].watch_expressions
        missing = [e for e in FACES if e not in watched]
        if missing:
            camera.set_expressions(list(watched) + missing)
        super().begin()

    def wants_control(self):
        now = self.robot.run_clock()
        if now - self._looked < CHECK_PERIOD:
            return False
        self._looked = now
        expression = self._read(now)

        # Seen in enough looks in a row?
        self._looks = self._looks + 1 if expression == self._candidate else 1
        self._candidate = expression
        if self._looks < CONFIRM_LOOKS:
            return False
        if expression != self._shown and self._shown is not None:
            self._shown = None # they have stopped making the one shown: it can be shown again later
        if expression is None or expression == self._shown or now - self._changed_at < MIN_GAP:
            return False
        self._wanted = expression
        return f"{expression.replace('_', ' ')} seen"

    def act(self):
        expression, face = self._wanted, FACES[self._wanted]
        self._shown, self._changed_at = expression, self.robot.run_clock()
        self.faces_shown += 1
        self.logger.info(f"{self.name}: {expression}, showing {face}")
        self.robot.show_emotion(face)

    def _read(self, now):
        """The expression to mirror in the newest result, or None."""
        result = self.robot.CAMERA.get_detection_data().get('detect_expression') or {}
        faces = result.get('faces') or []
        if not faces or time.time() - result.get('time', 0) > FRESH:
            self._closed_since = None
            return None
        face = faces[0] # the nearest; its expressions aren't sticky, unlike result['expressions']
        if self.log_scores and now - self._logged >= LOG_PERIOD:
            self._logged = now
            scores = face.get('blendshapes', {})
            self.logger.info("Expression scores: " + ", ".join(f"{name} {scores.get(name, 0):.2f}" for name in SCORES_LOGGED)
                             + f" -> {face.get('expressions', [])}")
        seen = face.get('expressions', [])
        if 'eyes_closed' in seen:
            self._closed_since = self._closed_since if self._closed_since is not None else now
        else:
            self._closed_since = None
        for expression in FACES:
            if expression in seen and (expression != 'eyes_closed' or now - self._closed_since >= EYES_CLOSED_TIME):
                return expression
        return None
