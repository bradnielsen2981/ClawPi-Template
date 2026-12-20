# Tests wander with the pretend robot and room from test_avoid_obstacles. Nothing is sent to the real robot.
# Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_run_control import Behaviour, BEHAVIOURS
from test_avoid_obstacles import DrivingRobot

class Wanders(Behaviour):
    """A goal that wanders."""
    name = 'wanders'
    def act(self): self.robot.wander()


class Wander(unittest.TestCase):
    def room(self, half_length, half_width, *boxes):
        self.robot = robot = DrivingRobot(half_length, half_width)
        robot.lidar.boxes.extend(boxes)
        self.addCleanup(robot.stop_task)
        self.data, wander = {}, robot.wander
        robot.wander = lambda **settings: self.data.update(wander(**settings))
        return robot

    def watch(self, seconds, until=lambda: False):
        """Waits, and returns the closest the robot's middle came to anything, and where it has been."""
        closest, places, end = math.inf, [], time.monotonic() + seconds
        while time.monotonic() < end and not until():
            closest = min(closest, float(self.robot.lidar.measure()[1].min()))
            places.append(self.robot.where()[:2])
            time.sleep(0.02)
        return closest, places

    def roams(self, *room, speed=0.3, closest=0.17): # 0.17 m is about the robot's own size
        robot = self.room(*room)
        worker = robot.start_routine('wander', speed=speed, timelimit=14)
        nearest, places = self.watch(16, until=lambda: not worker.is_alive())
        self.assertFalse(worker.is_alive() or robot.moving or robot.is_shutdown)
        self.assertEqual(self.data['result'], 'time limit')
        self.assertGreater(nearest, closest)
        self.assertGreater(robot.distance_driven, 1.2)
        self.assertGreater(self.data['turns'], 1)

    def test_roams_a_room(self):
        self.roams(1.2, 0.8)

    def test_roams_round_boxes(self):
        self.roams(1.5, 1.3, (0.8, 0.1, 0.1), (-0.5, 0.8, 0.15), (0.1, -0.8, 0.1))

    def test_turns_away_from_the_box(self):
        robot = self.room(3, 3, (0.7, 0.1, 0.1)) # a little to the left
        robot.start_routine('wander')
        self.watch(6, until=lambda: self.robot.where()[2] < -0.4)
        self.assertLess(robot.where()[2], -0.4) # right

    def test_waits_while_closed_in(self):
        robot = self.room(0.35, 0.35)
        robot.start_routine('wander')
        self.watch(1.5)
        self.assertFalse(robot.moving or robot.distance_driven)
        robot.lidar.walls = [(nx, ny, 2) for nx, ny, _ in robot.lidar.walls]
        self.watch(3, until=lambda: robot.distance_driven > 0.05)
        self.assertGreater(robot.distance_driven, 0.05)

    def test_lidar_stops_working(self):
        robot = self.room(3, 3)
        worker = robot.start_routine('wander')
        time.sleep(0.3)
        self.assertTrue(robot.moving)
        robot.lidar.broken = True
        time.sleep(0.2)
        self.assertFalse(robot.moving)
        robot.lidar.broken = False
        time.sleep(0.3)
        self.assertTrue(robot.moving) # only a moment without readings
        robot.lidar.broken = True
        worker.join(3)
        self.assertEqual((worker.is_alive(), self.data['result'], robot.is_shutdown), (False, 'no lidar readings', False))

    def test_stop_and_pause(self):
        robot = self.room(3, 3)
        worker = robot.start_routine('wander')
        time.sleep(0.3)
        robot.pause()
        time.sleep(0.2)
        self.assertFalse(robot.moving)
        robot.resume()
        time.sleep(0.2)
        self.assertTrue(robot.moving)
        robot.stop_task()
        worker.join(1)
        self.assertFalse(worker.is_alive() or robot.moving or robot.is_shutdown)

    def test_with_avoid_obstacles(self):
        robot = self.room(0.9, 0.7)
        robot.BEHAVIOURS = {**BEHAVIOURS, 'wanders': Wanders}
        worker = robot.play_behaviours(['avoid_obstacles', 'wanders'])
        nearest, _ = self.watch(8)
        self.assertTrue(worker.is_alive())
        self.assertGreater(nearest, 0.17)
        self.assertGreater(robot.distance_driven, 0.4)

    def test_refuses(self):
        robot = self.room(3, 3)
        for wrong in ({'speed': 0}, {'distance': -1}):
            with self.assertRaises(ValueError):
                robot.wander(**wrong)
        robot.lidar.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "lidar isn't running"):
            robot.wander()


if __name__ == '__main__':
    unittest.main()
