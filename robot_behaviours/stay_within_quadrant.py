# -*- coding: utf-8 -*-
# A background behaviour: keeps the robot inside the quadrant (the area marked out by lines) it was placed in.
#
# As soon as the line follower under the front of the robot sees a boundary line, it takes control of the wheels,
# reverses a little and turns. Then whatever it interrupted starts again.
#
# Which lines count is set on the line follower: ROBOT.LINE_FOLLOWER.set_mode('light_line') for light lines on
# a dark floor, 'dark_line' (the default) for dark lines on a light floor.

from movementlimits import MAX_LINEAR_SPEED
from .base import Behaviour


class StayWithinQuadrant(Behaviour):
    """Backs away and turns round when the robot reaches a boundary line on the floor."""
    name = 'stay_within_quadrant'
    priority = 10

    def setup(self, degrees=180, reverse_distance=0.1, reverse_speed=0.15):
        """
        Args:
            degrees (int/float): How far to turn after reversing off a line: usually 90 or 180.
                                 Positive = clockwise, negative = counterclockwise. Defaults to 180.
            reverse_distance (float): How far to back away from the line, in metres. Defaults to 0.1.
            reverse_speed (float): Speed to reverse at, in m/s. Defaults to 0.15.
        """
        if not degrees:
            raise ValueError("degrees can't be 0")
        if not reverse_speed:
            raise ValueError("reverse_speed can't be 0")
        self.degrees = degrees
        self.reverse_distance = abs(reverse_distance)
        self.reverse_speed = min(abs(reverse_speed), MAX_LINEAR_SPEED) # or it would stop short of reverse_distance
        self.boundaries_hit = 0
        self._warned = False

    def wants_control(self):
        sensors = self.robot.LINE_FOLLOWER.read()
        if sensors is None:
            if not self._warned:
                self.logger.warning(f"{self.name} can't work: the line follower can't be read")
                self._warned = True
            return False
        self._warned = False
        return "line seen" if any(sensors) else False

    def act(self):
        """Backs off the line and turns."""
        robot = self.robot
        self.boundaries_hit += 1
        robot.move_backward(self.reverse_distance / self.reverse_speed, speed=self.reverse_speed)
        try:
            robot.rotate_degrees(-self.degrees) # rotate_degrees counts anticlockwise as positive
        except RuntimeError as e: # no odometry: turn for the time it should take instead
            self.logger.warning(f"rotate_degrees failed ({e}), turning by time instead")
            seconds = abs(self.degrees) / 57.3 / robot.default_turn_speed # 57.3 degrees per radian
            robot.rotate(seconds, 'clockwise' if self.degrees > 0 else 'anticlockwise')
