# -*- coding: utf-8 -*-
# Robot behaviours, one in each file. There are two kinds (see base.py):
#   Goal behaviours do a whole job, such as automated_search, by calling routines one after another.
#   Background behaviours watch for something and take over when they see it, such as stay_within_quadrant.
#
# Choose them, put them in order of importance and play them on the dashboard's Robot Tester card, or in code:
#   ROBOT.play_behaviours(['stay_within_quadrant', 'explore'])    # most important first
#
# To add one: save a file in this folder containing a Behaviour class with its own name (copy one of the files), then
# press Reload on the dashboard's Robot Tester card. Nothing needs adding here.
import inspect

from interfaces.codefinder import import_folder, file_error
from .base import Behaviour

BEHAVIOURS = {}        # every behaviour: 'stay_within_quadrant' -> StayWithinQuadrant
GOAL_BEHAVIOURS = {}   # only the goal behaviours
ERRORS = []            # files that couldn't be used: [{'file', 'line', 'message'}]


def load_behaviours():
    """Reads the files in this folder (again) and fills in BEHAVIOURS."""
    modules, errors = import_folder('robot_behaviours', leave=('base',))
    found = {}
    for file, module in modules.items():
        classes = [cls for _, cls in inspect.getmembers(module, inspect.isclass)
                   if issubclass(cls, Behaviour) and cls.__module__ == module.__name__]
        if not any(cls.name for cls in classes):
            errors.append(file_error(f'{file}.py', "it needs a class made from Behaviour with a name, "
                                                   "e.g. name = 'my_behaviour'"))
        for cls in classes:
            if not cls.name:
                continue
            if cls.act is Behaviour.act:
                errors.append(file_error(f'{file}.py', f"{cls.__name__} needs an act() method"))
            elif cls.name in found:
                errors.append(file_error(f'{file}.py', f"another file already has a behaviour called {cls.name}"))
            else:
                found[cls.name] = cls
    for old in set(BEHAVIOURS) - set(found):
        del BEHAVIOURS[old]
    BEHAVIOURS.update(found)
    for old in set(GOAL_BEHAVIOURS) - set(found):
        del GOAL_BEHAVIOURS[old]
    for name, cls in found.items():
        if cls.is_goal():
            GOAL_BEHAVIOURS[name] = cls
        else:
            GOAL_BEHAVIOURS.pop(name, None)
    ERRORS[:] = errors

load_behaviours()
