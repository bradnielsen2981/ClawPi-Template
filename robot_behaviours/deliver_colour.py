# -*- coding: utf-8 -*-
# A goal behaviour: picks up a block of one colour and takes it to a person. It chains two routines,
# pick_up_colour and then place_near_person, and is finished when the block has been delivered or when either step
# gives up.
#
# Play it from the dashboard's Robot Tester card (Behaviours), by voice ("start deliver colour"), or in code with
# ROBOT.start_task('deliver_colour', colour='red').
#
# Don't play avoid_obstacles with it: picking up drives right up to the block, and delivering drives up to a person.
from .base import Behaviour


class DeliverColour(Behaviour):
    """Picks up a block of one colour and takes it to a person."""
    name = 'deliver_colour'
    priority = 90

    def setup(self, colour='red', release='put_down', timelimit=180):
        """
        Args:
            colour (str): The block's colour name from the colour calibration. Defaults to 'red'.
            release (str): 'put_down' puts it on the floor in front of the person, 'palm' gives it to them when they
                           hold out an open palm. Defaults to 'put_down'.
            timelimit (int/float): Seconds for the whole delivery. Defaults to 180.
        """
        if release not in ('put_down', 'palm'):
            raise ValueError("release has to be 'put_down' or 'palm'")
        self.colour, self.release, self.timelimit = colour, release, timelimit
        self.holding = False  # kept on self: after an interruption act() starts again from the top
        self.result = None

    def act(self):
        robot = self.robot
        if not self.holding and self.keep_going():
            picked = robot.pick_up_colour(colour=self.colour, timelimit=self._seconds_left())
            self.holding = picked.get('holding', False)
            if not self.holding:
                self.result = f"couldn't pick up the {self.colour} block ({picked.get('result')})"
        if self.holding and self.keep_going():
            placed = robot.place_near_person(timelimit=self._seconds_left(), release=self.release)
            if placed.get('result') in ('placed', 'handed over'):
                self.holding = False
                self.result = f"delivered the {self.colour} block ({placed['result']})"
            else:
                self.result = f"couldn't find anyone to take the {self.colour} block to ({placed.get('result')})"
        if self.result:
            self.logger.info(f"{self.name}: {self.result}")

    def _seconds_left(self):
        return max(1.0, self._endtime - self.robot.run_clock())
