# -*- coding: utf-8 -*-
# A background behaviour: raises the alarm when someone in front of the camera has fallen over.
#
# When the pose detector sees the nearest person lying down (their body nearer flat than upright) for hold_seconds,
# it beeps three times, shows a crying face and asks "Are you all right?". It alerts once for each fall: the person
# has to be seen standing (or at least not lying down) again, and QUIET_TIME has to pass, before it can alert again.
#
# It never uses the wheels, so it runs alongside whatever behaviour or routine is driving.
#
# The cost: it turns on the pose model and leaves it on while it plays, which uses a lot of the Pi's CPU and slows
# the other detectors. The camera only sees people in front of it, and the model is most reliable with one person
# in view, whole body showing.
import time

from .base import Behaviour

QUIET_TIME = 10      # seconds after an alert before it can alert again
FRESH = 1.0          # seconds: older pose results count as nobody seen (the model has stopped)
CHECK_PERIOD = 0.1   # seconds between looks at the pose results (the model gives about 18 a second)
MESSAGE = "Are you all right?"


class FallAlert(Behaviour):
    """Beeps, looks worried and asks if they are all right when it sees someone who has fallen over."""
    name = 'fall_alert'
    priority = 5
    uses_wheels = False

    def setup(self, hold_seconds=2, say=True):
        """
        Args:
            hold_seconds (int/float): How long someone has to be seen lying down before the alert. Defaults to 2.
            say (bool): Also ask "Are you all right?" out loud, even if the voice is switched off. Defaults to True.
        """
        if hold_seconds < 0:
            raise ValueError("hold_seconds can't be less than 0")
        self.hold_seconds, self.say = hold_seconds, say
        self.alerts = 0
        self._fallen_since = None   # when the person was first seen lying down, this time
        self._armed = True          # False after an alert, until they are seen not lying down
        self._quiet_until = 0
        self._looked, self._fallen = 0, False

    def begin(self):
        """Turns on the pose detector (the model can take a few seconds to load) and makes sure it reports falls."""
        camera = self.robot.CAMERA
        if camera.status != "Running":
            raise RuntimeError("the camera isn't running, so it can't watch for falls")
        camera.add_detector('detect_pose')
        watched = camera.detectors['detect_pose'].watch_gestures
        if 'fallen' not in watched:
            camera.set_pose_gestures(list(watched) + ['fallen'])
        super().begin()

    def wants_control(self):
        now = self.robot.run_clock() # stops while paused, so a pause doesn't count toward hold_seconds
        if now - self._looked >= CHECK_PERIOD:
            self._looked, self._fallen = now, self._sees_fall()
        if not self._fallen:
            self._fallen_since = None
            if self._fallen is False: # seen, and not lying down: ready for the next fall
                self._armed = True
            return False
        if self._fallen_since is None:
            self._fallen_since = now
        if self._armed and now - self._fallen_since >= self.hold_seconds and now >= self._quiet_until:
            return f"someone has fallen ({now - self._fallen_since:.0f} s)"
        return False

    def act(self):
        self._armed, self._quiet_until = False, self.robot.run_clock() + QUIET_TIME
        self.alerts += 1
        self.logger.warning(f"Fall alert {self.alerts}: someone has been lying down for {self.hold_seconds} s")
        robot = self.robot
        robot.beep(on_time=0.2, off_time=0.15, repeat=3)
        robot.show_emotion('crying')
        if self.say:
            robot.SOUND.say(MESSAGE, force=True) # an alert, so spoken even with the voice off

    def _sees_fall(self):
        """True if the newest pose result shows the nearest person lying down, False if standing (or sitting), and
        None if nobody is in view. Losing sight of someone on the floor isn't the same as seeing them get up."""
        pose = self.robot.CAMERA.get_detection_data().get('detect_pose') or {}
        if not pose.get('found') or time.time() - pose.get('time', 0) > FRESH:
            return None
        return 'fallen' in pose.get('gestures', []) # sticky for a moment, which smooths over a missed picture
