# -*- coding: utf-8 -*-
# The base class every robot behaviour is built on. A behaviour has two parts:
#
#   wants_control()   WHEN should it act? A quick check, about 50 times a second. Say yes by returning True, or better a
#                     short reason such as "line seen", which is shown on the dashboard.
#   act()             WHAT does it do? This may take as long as it likes and can call routines: self.robot.name(...)
#
# The behaviours are in order of importance. When several want control, the most important one gets the wheels and the
# others wait. If a more important one wants control part way through act(), act() is stopped, and later starts again
# from the top. So keep anything worth remembering on self, e.g. self.holding_block = True.
#
# There are two kinds:
#   A goal behaviour, e.g. automated_search, has only an act(). It always wants control, until act() gets to its end.
#   A background behaviour, e.g. stay_within_quadrant, has a wants_control() too.
#
# To make one: copy one of the files, and give the class and its 'name' new names. It is found by itself (press Reload
# on the dashboard's Robot Tester card). How the choice is made is in interfaces/behaviourmanager.py.
import inspect

from loggerinterface import get_logger


class Behaviour():
    name = None         # e.g. 'stay_within_quadrant'
    priority = 50       # its place in the dashboard's list to start with: 1 = most important. Goals go last by themselves.
    uses_wheels = True  # False: it never drives or calls routines, so it can act alongside the behaviour in control

    def __init__(self, robot, **settings):
        """
        Args:
            robot (RobotInterface): The robot this behaviour controls.
            **settings: The behaviour's own settings (see each behaviour's setup()).
        """
        self.robot = robot
        self.logger = get_logger('Robot.' + type(self).__name__) # logs/robot.log
        self.timelimit = None # seconds keep_going() allows, None for no limit. setup() can set it.
        self._endtime = float('inf')
        self.setup(**settings)

    #---FILL THESE IN-----------------------------------------------------------------------
    def setup(self, **settings):
        """Stores the behaviour's settings. Override this to give the behaviour its own settings."""
        if settings:
            raise TypeError(f"{self.name} has no settings called {', '.join(settings)}")

    def wants_control(self):
        """
        Should this behaviour act now? Keep it quick: no waiting, no driving and no sleeping.

        Returns:
            bool or str: A reason such as "line seen" (or True) to act, False if not.
        """
        return True

    def act(self):
        """Does the behaviour's job from start to finish. Use keep_going() as the check in any loop."""
        raise NotImplementedError

    #---USE THESE---------------------------------------------------------------------------
    def keep_going(self):
        """The loop check for act(). Waits while the robot is paused, and is False when the time limit is up. (Stop, or a
        more important behaviour, ends act() here too.)"""
        self.robot.wait_while_paused()
        return self.robot.run_clock() < self._endtime and (not self.uses_wheels or self.robot.task == self.name)

    #---USED BY THE MANAGER AND THE DASHBOARD-----------------------------------------------
    def begin(self):
        """Called once when Play is pressed, so the time limit isn't started again after an interruption."""
        if self.timelimit is not None:
            self._endtime = self.robot.run_clock() + self.timelimit

    @classmethod
    def is_goal(cls):
        """True for a goal behaviour: one without its own wants_control()."""
        return cls.wants_control is Behaviour.wants_control

    @classmethod
    def about(cls):
        """What it does: the first paragraph of the class's docstring."""
        text = inspect.cleandoc(cls.__dict__.get('__doc__') or cls.name.replace('_', ' '))
        return ' '.join(text.split('\n\n')[0].split())
