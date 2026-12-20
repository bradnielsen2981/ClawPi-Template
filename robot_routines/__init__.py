# -*- coding: utf-8 -*-
# Robot routines: each file holds one routine. A routine is a loop that uses the robot's interfaces (camera, lidar,
# line follower, wheels...) to do one thing, e.g. drive toward a colour. Behaviours (robot_behaviours/) combine routines.
#
# To add a routine: save a file in this folder containing a function with the SAME name as the file, e.g. follow_me.py
# with "def follow_me(self, timelimit=10):" (there is a pattern to copy in routine_tools.py). Then press Reload on the
# dashboard's Robot Tester card. Nothing needs adding here.
#
# Robot in robot.py inherits from Routines, so every routine is called as self.name(...) / ROBOT.name(...).
import inspect

from interfaces.codefinder import import_folder, file_error
from interfaces.robotinterface import RobotInterface

ERRORS = []   # files that couldn't be used: [{'file', 'line', 'message'}]


class Routines:
    ROUTINES = []   # the routines' names: used by ROBOT.start_routine(name), the dashboard and the voice agent


def load_routines():
    """Reads the files in this folder (again) and makes each routine a method of Routines."""
    modules, errors = import_folder('robot_routines')
    modules.pop('routine_tools', None) # helpers, not a routine
    found = {}
    for name, module in modules.items():
        function = getattr(module, name, None)
        if not inspect.isfunction(function):
            errors.append(file_error(f'{name}.py', f"it needs a function with the same name: def {name}(self):"))
        elif list(inspect.signature(function).parameters)[:1] != ['self']:
            errors.append(file_error(f'{name}.py', f"the first argument has to be self: def {name}(self, ...):",
                                     function.__code__.co_firstlineno))
        elif hasattr(RobotInterface, name):
            errors.append(file_error(f'{name}.py', f"the robot already has something called {name}: choose another name"))
        else:
            found[name] = function
    for name in Routines.ROUTINES:
        if name not in found:
            delattr(Routines, name)
    for name, function in found.items():
        setattr(Routines, name, function)
    Routines.ROUTINES[:] = found
    ERRORS[:] = errors

load_routines()
