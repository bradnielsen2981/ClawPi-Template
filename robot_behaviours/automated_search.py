# -*- coding: utf-8 -*-
# A goal behaviour: searches the area on its own. This is the file for YOUR search code (see act() below).
#
# Play it from the dashboard's Robot Tester card (Behaviours), by voice ("start automated search"), or in code with
# ROBOT.start_task('automated_search', timelimit=60).
#
# Stop ends it. Pause, or driving by hand, holds it until someone presses Resume.
import time

from .base import Behaviour


class AutomatedSearch(Behaviour):
    """Searches the area on its own until stopped or the time limit is reached."""
    name = 'automated_search'

    def setup(self, timelimit=300):
        """
        Args:
            timelimit (int/float): Seconds to search for. Defaults to 300.
        """
        self.timelimit = timelimit

    def act(self):
        """Your search. Call the routines in robot_routines/ with robot.name(...), one after another."""
        robot = self.robot
        while self.keep_going(): # waits here while paused; ends on Stop or when the time is up

            # STUDENT CODE GOES HERE, for example:
            # data = robot.move_direction_until_detection(movetype='turnleft', detection_types=['colour'],
            #                                             detection_colours=['red'], timelimit=10)
            # robot.move_toward_colour_detected(colour='red', timelimit=10)

            time.sleep(0.05) # stops an empty loop using all of the CPU
