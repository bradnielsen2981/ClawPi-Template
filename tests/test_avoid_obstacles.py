# Tests avoid_obstacles with a pretend robot that really "drives" round a pretend room: its position is worked out from
# the wheel commands, and the lidar readings from its position. Nothing is sent to the real robot.
# Run from the project folder:   python3 -m unittest discover tests
import logging, math, os, sys, threading, time, unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_run_control import FakeRobot
from lidarinterface import LidarInterface
from robot_behaviours import BEHAVIOURS, Behaviour

SCAN_PERIOD = 0.18 # seconds: the real lidar gives 5 or 6 scans a second

class FakeLidar(LidarInterface):
    """The real lidar's calculations on made-up scans of a room, with boxes in it."""
    def __init__(self, robot, half_length, half_width):
        self.robot, self.max_range, self.status = robot, 12.0, "Running"
        self.walls = [(1, 0, half_length), (-1, 0, half_length), (0, 1, half_width), (0, -1, half_width)]
        self.boxes = [] # (x, y, radius)
        self.broken = False
        self.taken, self.scan = 0, None
    def get_scan(self):
        if self.broken:
            return None, None
        if time.monotonic() - self.taken > SCAN_PERIOD:
            self.taken, self.scan = time.monotonic(), self.measure()
        return self.scan
    def wait_for_new_scan(self, timeout=1.0):
        time.sleep(SCAN_PERIOD)
        return True
    def measure(self):
        x, y, heading = self.robot.where()
        angles = np.arange(-180, 180, 1.0)
        ranges = np.full(angles.shape, np.inf)
        dx, dy = np.cos(np.radians(angles) + heading), np.sin(np.radians(angles) + heading)
        for nx, ny, far in self.walls:
            toward = dx * nx + dy * ny
            with np.errstate(divide='ignore', invalid='ignore'):
                ranges = np.where(toward > 1e-6, np.minimum(ranges, (far - x * nx - y * ny) / toward), ranges)
        for bx, by, radius in self.boxes:
            along = (bx - x) * dx + (by - y) * dy
            off = (bx - x) ** 2 + (by - y) ** 2 - along ** 2
            hit = (along > 0) & (off < radius ** 2)
            ranges[hit] = np.minimum(ranges[hit], along[hit] - np.sqrt(radius ** 2 - off[hit]))
        return angles, ranges

class DrivingRobot(FakeRobot):
    def __init__(self, half_length=1.0, half_width=1.0):
        super().__init__()
        self.hardware_logger = logging.getLogger('fake robot')
        self.default_turn_speed = math.radians(90)
        self._pose, self._moved = [0.0, 0.0, 0.0], time.monotonic()
        self._pose_lock = threading.Lock()
        self.lidar = FakeLidar(self, half_length, half_width)
        self.distance_driven = 0
    LIDAR = property(lambda self: self.lidar)
    def where(self):
        with self._pose_lock:
            now = time.monotonic()
            seconds, self._moved = now - self._moved, now
            forward, left, turn = self._velocity
            x, y, heading = self._pose
            self._pose = [x + (forward * math.cos(heading) - left * math.sin(heading)) * seconds,
                          y + (forward * math.sin(heading) + left * math.cos(heading)) * seconds, heading + turn * seconds]
            self.distance_driven += abs(forward) * seconds
            return tuple(self._pose)
    # The wheels: the position is brought up to date just before the speed changes
    _velocity = (0.0, 0.0, 0.0)
    @property
    def velocity(self): return self._velocity
    @velocity.setter
    def velocity(self, value):
        self.where()
        self._velocity = value
    def get_yaw(self, timeout=1.0):
        return self.where()[2]

class Blind(Behaviour):
    """A goal that just drives forward."""
    name = 'blind'
    def setup(self, speed=0.3, timelimit=60): self.speed, self.timelimit = speed, timelimit
    def act(self):
        while self.keep_going():
            self.robot.set_velocity(self.speed)
            time.sleep(0.03)


class AvoidObstacles(unittest.TestCase):
    def setup_robot(self, **room):
        self.robot = DrivingRobot(**room)
        self.robot.BEHAVIOURS = {**BEHAVIOURS, 'blind': Blind}
        self.addCleanup(self.robot.stop_task)

    def play(self, goal=None, **settings):
        self.worker = self.robot.play_behaviours([('avoid_obstacles', settings), ('blind', goal or {})])
        time.sleep(0.1)

    def watch(self, seconds, until=lambda: False):
        """Waits, and returns the closest the robot's middle came to anything on the way."""
        closest, end = math.inf, time.monotonic() + seconds
        while time.monotonic() < end and not until():
            closest = min(closest, float(self.robot.lidar.measure()[1].min()))
            time.sleep(0.02)
        return closest

    in_control = property(lambda self: self.robot.run_state()['in_control'])

    def test_drives_round_a_room_without_touching_anything(self):
        self.setup_robot(half_length=0.9, half_width=0.7)
        self.play()
        closest = self.watch(14)
        self.assertFalse(self.robot.is_shutdown)
        self.assertTrue(self.worker.is_alive())
        self.assertGreater(closest, 0.17) # about the robot's own size
        self.assertGreater(self.robot.distance_driven, 1.5) # it keeps finding a way on

    def test_turns_away_from_a_box(self):
        self.setup_robot(half_length=3, half_width=3)
        self.robot.lidar.boxes.append((0.6, 0.1, 0.1))
        self.play()
        self.watch(3, until=lambda: self.in_control == 'avoid_obstacles')
        self.assertRegex(self.robot.run_state()['reason'], r'something \d+ cm ahead')
        self.watch(4, until=lambda: self.in_control == 'blind')
        self.assertEqual(self.in_control, 'blind')
        self.assertLess(self.robot.where()[2], 0) # the box was on the left, so it turned right

    def test_stop_waits_for_the_way_to_clear(self):
        self.setup_robot(half_length=3, half_width=3)
        self.robot.lidar.boxes.append((0.6, 0, 0.1))
        self.play(action='stop')
        self.watch(3, until=lambda: self.in_control == 'avoid_obstacles')
        time.sleep(0.1)
        before = self.robot.where()
        self.watch(1)
        self.assertEqual((self.in_control, self.robot.where()), ('avoid_obstacles', before))
        self.robot.lidar.boxes.clear()
        self.watch(1, until=lambda: self.in_control == 'blind')
        time.sleep(0.1)
        self.assertEqual((self.in_control, self.robot.moving), ('blind', True))

    def test_closed_in(self):
        self.setup_robot(half_length=0.3, half_width=0.3)
        self.play()
        self.watch(1.5)
        self.assertEqual(self.in_control, 'avoid_obstacles')
        self.assertFalse(self.robot.moving)

    def test_reversing_is_not_blocked(self):
        self.setup_robot(half_length=3, half_width=3)
        self.robot.lidar.boxes.append((0.35, 0, 0.1)) # right in front
        self.play(goal={'speed': -0.2})
        self.watch(0.6)
        self.assertEqual(self.in_control, 'blind')
        self.assertLess(self.robot.where()[0], -0.05)

    def test_lidar_stops_working(self):
        self.setup_robot(half_length=3, half_width=3)
        self.play()
        self.robot.lidar.broken = True
        self.watch(0.3)
        self.assertEqual((self.in_control, self.robot.run_state()['reason']), ('avoid_obstacles', 'no lidar readings'))
        self.assertFalse(self.robot.moving)
        self.robot.lidar.broken = False
        self.watch(0.5)
        self.assertEqual(self.in_control, 'blind')

    def test_will_not_play_without_a_lidar(self):
        self.setup_robot()
        self.robot.lidar.status = "Fail"
        self.play()
        self.worker.join(1)
        self.assertIn("lidar isn't running", self.robot.run_state()['last']['result'])
        self.assertFalse(self.robot.distance_driven)

    def test_settings(self):
        self.setup_robot()
        for wrong in ({'action': 'jump'}, {'distance': 0}, {'width': 400}):
            with self.assertRaises(ValueError):
                self.robot.play_behaviours([('avoid_obstacles', wrong)])


if __name__ == '__main__':
    unittest.main()
