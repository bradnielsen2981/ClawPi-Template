# How fast the robot is ever allowed to go. SAFETY: these protect the robot, so change them with care.
#
# They are deliberately not settings. ClawPi (clawpiinterface.py) keeps every movement command inside them, whatever
# speed it is asked for, and the sliders on the config page (configinterface.py) stop at the same numbers.
import math

MAX_DRIVE_CM = 30   # cm per second, in any direction
MAX_TURN_DEG = 90   # degrees per second (a quarter turn every second)

# The slowest the sliders go: slower than this the wheels may not turn the robot at all
MIN_DRIVE_CM = 5
MIN_TURN_DEG = 20

MAX_LINEAR_SPEED = MAX_DRIVE_CM / 100            # the same limits in m/s and rad/s, as ROS uses them
MAX_ANGULAR_SPEED = math.radians(MAX_TURN_DEG)

# If no new movement command arrives for this long, the robot stops by itself (see ClawPi._auto_stop_loop), so a
# program that forgets to stop can't drive it into a wall. Anything that drives for longer must keep sending commands.
AUTO_STOP_SECONDS = 3.0
