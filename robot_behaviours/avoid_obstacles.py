# -*- coding: utf-8 -*-
# A background behaviour: keeps the robot from driving forward into things, using the lidar.
#
# When something is close in front while the robot is driving forward, it takes control, which stops the wheels. Then it
# turns toward the most open space (action 'steer') or waits for the way to clear (action 'stop'). After that, whatever
# it interrupted starts again.
#
# What it can't do:
#   The lidar only sees things at its own height. It misses low things, table tops, stairs and the robot's own claw.
#   It only looks ahead, so it doesn't protect the robot when it reverses or slides sideways.
#   A goal that drives right up to something, e.g. to pick it up, needs a smaller distance or this turned off.
import time

from .base import Behaviour

MARGIN = 5           # cm further than distance that has to be free before it lets go, so it doesn't start again at once
FORWARD_ANGLES = 120 # it looks this far to each side for a way out first, so it doesn't just go back the way it came


class AvoidObstacles(Behaviour):
    """Stops the robot driving into things in front of it, and turns toward open space."""
    name = 'avoid_obstacles'
    priority = 20

    def setup(self, distance=35, width=60, action='steer'):
        """
        Args:
            distance (int/float): How close something can get, in cm from the lidar (the middle of the robot).
                                  Defaults to 35.
            width (int/float): How wide an area in front to watch, in degrees. Defaults to 60.
            action (str): 'steer' turns toward open space. 'stop' waits until the way is clear.
        """
        if action not in ('steer', 'stop'):
            raise ValueError("action has to be 'steer' or 'stop'")
        if distance <= 0 or not 0 < width <= 180:
            raise ValueError("distance has to be more than 0, and width from 1 to 180")
        self.distance, self.width, self.action = distance, width, action

    def begin(self):
        """Starts the lidar (this can take a few seconds) before anything is allowed to drive."""
        if self.robot.LIDAR.status != "Running":
            raise RuntimeError("the lidar isn't running, so it can't look for obstacles")
        super().begin()

    def wants_control(self):
        if not self.robot.driving_forward:
            return False # still, turning or backing away: nothing in front to hit
        ahead = self.robot.get_distance_ahead(self.width) # metres
        if ahead is None:
            return "no lidar readings" # driving blind, so stop
        return f"something {ahead * 100:.0f} cm ahead" if ahead * 100 < self.distance else False

    def act(self):
        while self.keep_going() and not self.is_clear():
            way = self.way_out() if self.action == 'steer' else None
            if way is None:
                time.sleep(0.05) # nothing to do but wait (the wheels are already stopped)
                continue
            self.logger.info(f"Turning {way['angle']:.0f} degrees, where {way['distance'] * 100:.0f} cm is free")
            self.robot.turn_by(way['angle'])
            for _ in range(2): # the first scan may have been started during the turn
                self.robot.LIDAR.wait_for_new_scan()

    def is_clear(self):
        """True if there is enough space in front to drive on. False if the lidar has no readings."""
        return self.robot.LIDAR.is_clear((self.distance + MARGIN) / 100, 0, self.width)

    def way_out(self):
        """The most open direction, {'angle', 'distance'}, or None if the robot is closed in."""
        for furthest in (FORWARD_ANGLES, 180):
            way = self.robot.LIDAR.get_clearest_direction(self.width, -furthest, furthest)
            if way is not None and way['distance'] * 100 > self.distance + MARGIN:
                return way
        return None
