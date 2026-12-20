# -*- coding: utf-8 -*-
# A goal behaviour: wanders about. A small example of act() calling a routine, and something to play alongside
# stay_within_quadrant to see one behaviour interrupt another.
import time

from .base import Behaviour


class Explore(Behaviour):
    """Drives forward until the lidar sees something close, turns, and drives on."""
    name = 'explore'

    def setup(self, timelimit=60, distance=40, degrees=100):
        """
        Args:
            timelimit (int/float): Seconds to explore for. Defaults to 60.
            distance (int/float): How close to get to things before turning, in cm. Defaults to 40.
            degrees (int/float): How far to turn. Positive = left, negative = right. Defaults to 100.
        """
        self.timelimit, self.distance, self.degrees = timelimit, distance, degrees

    def act(self):
        robot = self.robot
        give_up = time.monotonic() + 5
        while robot.get_distance_ahead() is None: # the lidar takes a moment to start
            if time.monotonic() > give_up:
                raise RuntimeError("the lidar isn't giving any readings, so exploring isn't safe")
            self.keep_going()
            time.sleep(0.1)
        while self.keep_going():
            robot.move_direction_until_detection(movetype='forward', detection_types=['lidar'],
                                                 distanceto=self.distance, timelimit=5)
            ahead = robot.get_distance_ahead()
            if ahead is None:
                raise RuntimeError("the lidar has stopped giving readings, so exploring isn't safe")
            if ahead < self.distance / 100: # it stopped for something, not for the time
                robot.rotate_degrees(self.degrees)
