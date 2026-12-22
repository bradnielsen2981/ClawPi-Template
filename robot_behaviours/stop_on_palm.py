# -*- coding: utf-8 -*-
# A background safety behaviour: holding an open palm up to the camera stops everything, the same as the dashboard's
# Stop button: the behaviours, any routine, and the wheels.
#
# To protect a routine such as wander or follow_colour: play stop_on_palm (with any other behaviours) first, then
# start the routine. A routine started while behaviours are playing joins in, so the palm stops it too.
#
# It only works while the camera can see the hand, and it takes hold_seconds plus a picture or two to react. It
# helps, but it is no replacement for the Stop button or picking the robot up.
#
# The cost: it turns on the hand model and leaves it on while it plays, which uses a lot of the Pi's CPU (nothing
# extra if the hand detector is on anyway, e.g. for hand_control).
import time

from .base import Behaviour

CHECK_PERIOD = 0.05  # seconds between looks at the hand results
FRESH = 0.5          # seconds: older results count as no hand (the model has stopped)


class StopOnPalm(Behaviour):
    """Stops everything when someone holds an open palm up to the camera."""
    name = 'stop_on_palm'
    priority = 1
    uses_wheels = False

    def setup(self, hold_seconds=0.5):
        """
        Args:
            hold_seconds (int/float): How long the palm has to be held up, so a hand waved past doesn't count.
                                      Defaults to 0.5.
        """
        if hold_seconds < 0:
            raise ValueError("hold_seconds can't be less than 0")
        self.hold_seconds = hold_seconds
        self._palm_since = None
        self._looked = 0

    def begin(self):
        """Turns on the hand detector (the model can take a few seconds to load) and makes sure it reports palms."""
        camera = self.robot.CAMERA
        if camera.status != "Running":
            raise RuntimeError("the camera isn't running, so it can't watch for a palm")
        camera.add_detector('detect_hand')
        watched = camera.detectors['detect_hand'].watch_gestures
        if 'open_palm' not in watched:
            camera.set_hand_gestures(list(watched) + ['open_palm'])
        super().begin()

    def wants_control(self):
        now = self.robot.run_clock()
        if now - self._looked < CHECK_PERIOD:
            return False
        self._looked = now
        if not self._sees_palm():
            self._palm_since = None
            return False
        if self._palm_since is None:
            self._palm_since = now
        return "palm held up" if now - self._palm_since >= self.hold_seconds else False

    def act(self):
        self._palm_since = None
        self.logger.warning("Open palm held up: stopping everything")
        self.robot.beep()
        self.robot.stop_task()

    def _sees_palm(self):
        """True if any hand in the newest result is an open palm."""
        result = self.robot.CAMERA.get_detection_data().get('detect_hand') or {}
        if time.time() - result.get('time', 0) > FRESH:
            return False
        return any(hand.get('gesture') == 'open_palm' for hand in result.get('hands') or []) # not the sticky list
