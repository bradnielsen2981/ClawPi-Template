# This is where your main robot code resides. It brings everything together:
#   RobotInterface (interfaces/robotinterface.py) - the robot's hardware, camera, sensors, sound and safety
#   Routines (robot_routines/)                     - routines: loops that do one thing, e.g. drive toward a colour
#   Behaviours (robot_behaviours/)                 - whole jobs made of routines, e.g. automated_search, and rules that
#                                                    watch in the background, e.g. stay_within_quadrant
#   Robot (this file)                              - puts them together
#
# The self.task and self.routine variables keep track of what the robot is doing:
#   self.task is the behaviour in control (e.g. 'automated_search') or None,
#   self.routine is the routine running inside it (e.g. 'face_tracking') or "Ready".
# Several threads use them at once (Flask requests, the voice agent, behaviours), so READ them freely but CHANGE them
# only with self.set_task(), self.stop_task(), self.set_routine() and self.stop_routine(), which use a lock.

import logging, sys, os, time
from interfaces.robotinterface import RobotInterface
from robot_routines import Routines, load_routines
from robot_behaviours import load_behaviours
from interfaces.databaseinterface import Database
from interfaces.configinterface import Config

class Robot(RobotInterface, Routines):
    def __init__(self, DATABASE=None, CONFIG=None):
        # Connect the database securely
        if DATABASE is None:
            self.DATABASE = Database("databases/test.db")
        else:
            self.DATABASE = DATABASE
        # Saved settings (the config table, see interfaces/configinterface.py), applied while the robot starts
        self.CONFIG = CONFIG if CONFIG is not None else Config(self.DATABASE)

        load_routines() # use the newest version of the students' files
        load_behaviours()

        # Initialize the underlying hardware and camera threads
        super().__init__()
        return

    def reload_files(self):
        """
        Reads the files in robot_routines/ and robot_behaviours/ again, so new and changed ones can be used without
        restarting (the dashboard's Reload button).

        Returns:
            bool: False, with nothing changed, if a routine or behaviour is running.
        """
        with self._start_lock: # nothing can start half way through
            if self.is_busy or self.is_shutdown:
                return False
            load_routines()
            load_behaviours()
        if hasattr(self.SOUND, 'add_robot_commands'):
            self.SOUND.add_robot_commands(self) # the voice commands too
        return True

# Only execute if this is the main file, good for testing code
if __name__ == '__main__':
    print("\033c")
    ROBOT = Robot(DATABASE=None)

    try:
        ROBOT.stop()
        input("Press enter to begin testing:")

        # You can test student functions here
        # ROBOT.start_task('automated_search', timelimit=10).join() # .join() waits for it to finish
        # data = ROBOT.move_direction_until_detection(movetype='forward', distanceto=50, detection_types=['lidar','colour'],
        #                                             confirmlevel=2, detection_colours=['red'], timelimit=10)
        # print(data)

    except KeyboardInterrupt:
        print("\n[!] Testing interrupted.")
    finally:
        # Guarantee safe shutdown
        ROBOT.shutdown()
