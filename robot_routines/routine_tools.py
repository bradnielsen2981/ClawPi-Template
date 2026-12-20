# -*- coding: utf-8 -*-
# Settings and helpers shared by the routines. A routine usually looks like this:
#
#   def my_routine(self, timelimit=30):
#       self.set_routine("my_routine")
#       try:
#           with using_detectors(self, "detect_colour"):          # on while it runs, then put back as they were
#               endtime = self.run_clock() + timelimit
#               while routine_running(self, "my_routine", endtime):  # handles Stop, Pause and the time limit
#                   data = self.CAMERA.wait_for_detection()
#                   ...
#       except Exception as e:
#           self.emergency_shutdown(f"my_routine crashed: {e}")
#           raise
#       finally:
#           self.stop_routine()
from contextlib import contextmanager


def routine_running(robot, name, endtime):
    """
    The check at the top of a routine's loop. Waits while the robot is paused.

    Args:
        robot (RobotInterface): The robot (self in a routine).
        name (str): The routine's name, as given to set_routine().
        endtime (float): When to finish: robot.run_clock() + timelimit. Waiting doesn't use up the time limit.

    Returns:
        bool: True to go round the loop again, False if the routine was stopped or is out of time.
    """
    robot.wait_while_paused() # on Stop, or when a more important behaviour takes over, this ends the routine
    return robot.routine == name and robot.run_clock() < endtime


@contextmanager
def using_detectors(robot, *names):
    """
    Turns camera detectors on for the code inside a 'with' block, then puts the detectors and the detection colours
    back exactly as they were:

        with using_detectors(self, 'detect_colour'):
            self.CAMERA.add_detection_colour('red')
    """
    detectors_before = robot.CAMERA.get_detectors()
    colours_before = robot.CAMERA.get_detection_colours()
    try:
        for name in names:
            robot.CAMERA.add_detector(name)
        yield
    finally:
        if robot.is_latest_run: # otherwise something newer is using the camera
            robot.CAMERA.set_detectors(detectors_before)
            robot.CAMERA.set_detection_colours(colours_before)


def clamp(value, low, high):
    """value, kept between low and high."""
    return max(low, min(high, value))


class PID():
    """
    Turns an error (how far something is from where it should be) into a correction, such as a turn speed.

        turn = PID(kp=0.006, limit=1.0)
        self.set_velocity(angular_z=turn.update(320 - x, self.run_clock()))

    Start with kp only. Add a little kd if it wobbles, and a little ki if it never quite gets there.
    """
    def __init__(self, kp, ki=0.0, kd=0.0, limit=None):
        """
        Args:
            kp (float): Proportional gain: correction per unit of error.
            ki (float): Integral gain: correction for an error that lasts.
            kd (float): Derivative gain: damps a fast-changing error.
            limit (float, optional): The largest correction, either way.
        """
        self.kp, self.ki, self.kd, self.limit = kp, ki, kd, limit
        self.reset()

    def reset(self):
        """Forgets earlier errors. Call it after losing sight of the target."""
        self._total = 0.0
        self._last_error = self._last_time = None

    def update(self, error, now):
        """The correction for this error. now is the time in seconds (use self.run_clock())."""
        change = 0.0
        if self._last_time is not None and now > self._last_time:
            seconds = now - self._last_time
            self._total += error * seconds
            if self.ki and self.limit is not None: # so it can't build up without end
                self._total = clamp(self._total, -self.limit / abs(self.ki), self.limit / abs(self.ki))
            change = (error - self._last_error) / seconds
        self._last_error, self._last_time = error, now
        correction = self.kp * error + self.ki * self._total + self.kd * change
        return correction if self.limit is None else clamp(correction, -self.limit, self.limit)
