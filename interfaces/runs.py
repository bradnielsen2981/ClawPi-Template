# -*- coding: utf-8 -*-
# What "something running on the robot" is, shared by robotinterface.py and behaviourmanager.py.

class RunCancelled(BaseException):
    """
    Raised inside a routine or behaviour that has been stopped, to end it (its 'finally' blocks still run).
    Like KeyboardInterrupt it isn't an Exception, so a routine's 'except Exception' doesn't take Stop for a crash.
    """

class Run():
    """
    One thing started on the robot, from start to finish: a routine, or the behaviours being played. Each act() of a
    behaviour is a Run inside that one (its parent), so stopping the parent stops it too.
    """
    def __init__(self, name, parent=None, uses_wheels=True, manager=None):
        self.name = name
        self.parent = parent
        self.uses_wheels = uses_wheels
        self.manager = manager # the BehaviourManager, if this is behaviours being played
        self.finished = False
        self.result = None     # how it ended, for the dashboard: 'finished', 'was stopped' or what went wrong
        self._cancelled = self._replaced = False

    @property
    def cancelled(self):
        """Stop was pressed, something else was started instead, or a more important behaviour took over."""
        return self._cancelled or (self.parent is not None and self.parent.cancelled)
    @cancelled.setter
    def cancelled(self, value):
        self._cancelled = value

    @property
    def replaced(self):
        """Something newer has started, so this one must leave the camera's detectors alone while it cleans up."""
        return self._replaced or (self.parent is not None and self.parent.replaced)
    @replaced.setter
    def replaced(self, value):
        self._replaced = value
