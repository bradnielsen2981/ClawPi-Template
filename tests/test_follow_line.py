# Tests follow_line_sensors with a pretend robot that "drives" over pretend tape: its position is worked out from the
# wheel commands, and the four line sensors from its position. Nothing is sent to the real robot.
# Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_run_control import Behaviour, BEHAVIOURS
from test_avoid_obstacles import DrivingRobot
from linefollowerinterface import LineFollowerInterface

AHEAD, SPACING, TAPE = 0.085, 0.015, 0.019 # metres: sensors in front of the middle, between sensors, width of the tape

class FakeLineFollower(LineFollowerInterface):
    """The real line follower's calculations, on made-up tape. on_tape(x, y) is how far a point is from the middle of it."""
    def __init__(self, robot, distance_to_tape):
        self.robot, self.distance_to_tape = robot, distance_to_tape
        self.mode, self.available, self.error, self.light_tape = 'dark_line', True, None, False
        self.broken = False
    def read(self):
        if self.broken:
            return None
        x, y, heading = self.robot.where()
        dark = []
        for left in (1.5, 0.5, -0.5, -1.5):
            left *= SPACING
            on = self.distance_to_tape(x + AHEAD * math.cos(heading) - left * math.sin(heading),
                                       y + AHEAD * math.sin(heading) + left * math.cos(heading)) < TAPE / 2
            dark.append(on != self.light_tape)
        return dark if self.mode == 'dark_line' else [not d for d in dark]

def piece(x1, y1, x2, y2):
    """Distance to a straight piece of tape."""
    def distance(x, y):
        dx, dy = x2 - x1, y2 - y1
        along = max(0, min(1, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
        return math.hypot(x - x1 - along * dx, y - y1 - along * dy)
    return distance

def tape(*pieces):
    return lambda x, y: min(distance(x, y) for distance in pieces)

CROSS = tape(piece(0, 0, 2, 0), piece(0.4, -1, 0.4, 1))

class FollowsLine(Behaviour):
    """A goal that follows a line."""
    name = 'follows_line'
    def act(self): self.robot.follow_line_sensors()


class FollowLine(unittest.TestCase):
    def follow(self, distance_to_tape, light_tape=False, start=(0.0, 0.0, 0.0), **settings):
        self.robot = robot = DrivingRobot()
        robot._pose = list(start)
        robot.LINE_FOLLOWER = FakeLineFollower(robot, distance_to_tape)
        robot.LINE_FOLLOWER.light_tape = light_tape
        self.addCleanup(robot.stop_task)
        self.data = {}
        follow = robot.follow_line_sensors
        robot.follow_line_sensors = lambda **kwargs: self.data.update(follow(**kwargs))
        return robot.start_routine('follow_line_sensors', **settings)

    def finish(self, worker, seconds):
        worker.join(seconds)
        self.assertFalse(worker.is_alive())
        self.assertFalse(self.robot.is_shutdown)
        self.assertFalse(self.robot.moving)
        return self.data['result'], self.data['junctions']

    def test_a_lap_of_a_loop(self):
        loop = lambda x, y: abs(math.hypot(x, y) - 0.35)
        worker = self.follow(loop, start=(0.35, 0, math.pi / 2), speed=0.25, timelimit=14)
        furthest, total, last = 0, 0, 0
        while worker.is_alive() and total < 2 * math.pi:
            x, y, _ = self.robot.where()
            angle = math.atan2(y, x)
            total, last = total + (angle - last + math.pi) % (2 * math.pi) - math.pi, angle
            furthest = max(furthest, loop(x, y))
            time.sleep(0.02)
        self.assertGreaterEqual(total, 2 * math.pi)
        self.assertLess(furthest, 0.05)

    def test_stops_at_a_crossing(self):
        result = self.finish(self.follow(CROSS), 8)
        self.assertEqual(result, ('junction', 1))
        self.assertAlmostEqual(self.robot.where()[0] + AHEAD, 0.4, delta=0.03)

    def test_straight_over_a_crossing_to_the_end_of_the_line(self):
        line = tape(piece(0, 0, 0.8, 0), piece(0.4, -1, 0.4, 1))
        result = self.finish(self.follow(line, at_junction='straight'), 15)
        self.assertEqual(result, ('line lost', 1))
        self.assertAlmostEqual(self.robot.where()[0] + AHEAD, 0.85, delta=0.15)

    def turns(self, way, sign, line=CROSS):
        self.follow(line, at_junction=way)
        end = time.monotonic() + 9
        while abs(self.robot.where()[1]) < 0.25 and time.monotonic() < end:
            time.sleep(0.02)
        x, y, heading = self.robot.where()
        self.assertGreaterEqual(y * sign, 0.25)
        self.assertAlmostEqual(x, 0.4, delta=0.04)
        self.assertAlmostEqual(heading * sign, math.pi / 2, delta=0.25)

    def test_left_at_a_crossing(self):
        self.turns('left', 1)

    def test_right_at_a_crossing(self):
        self.turns('right', -1)

    def test_square_corner(self):
        self.turns('right', -1, tape(piece(0, 0, 0.4, 0), piece(0.4, 0, 0.4, -1)))

    def test_gap_in_the_line(self):
        line = tape(piece(0, 0, 0.3, 0), piece(0.335, 0, 2, 0))
        self.follow(line)
        time.sleep(4.5)
        self.assertGreater(self.robot.where()[0], 0.4)

    def test_bend_sharper_than_it_can_steer(self):
        self.follow(tape(piece(0, 0, 0.3, 0), piece(0.3, 0, 0.6, 0.45)), speed=0.25)
        end = time.monotonic() + 7
        while self.robot.where()[1] < 0.2 and time.monotonic() < end:
            time.sleep(0.02)
        self.assertGreaterEqual(self.robot.where()[1], 0.2)

    def test_light_line(self):
        result = self.finish(self.follow(CROSS, light_tape=True, mode='light_line'), 8)
        self.assertEqual(result, ('junction', 1))
        self.assertEqual(self.robot.LINE_FOLLOWER.mode, 'dark_line') # put back

    def test_no_line(self):
        self.assertEqual(self.finish(self.follow(lambda x, y: 1), 8), ('line lost', 0))

    def test_time_limit(self):
        self.assertEqual(self.finish(self.follow(piece(0, 0, 9, 0), timelimit=0.5), 2), ('time limit', 0))

    def test_sensors_stop_working(self):
        worker = self.follow(piece(0, 0, 9, 0))
        time.sleep(0.4)
        self.assertTrue(self.robot.moving)
        self.robot.LINE_FOLLOWER.broken = True
        time.sleep(0.2)
        self.assertFalse(self.robot.moving)
        self.robot.LINE_FOLLOWER.broken = False
        time.sleep(0.2)
        self.assertTrue(self.robot.moving) # only a moment without readings
        self.robot.LINE_FOLLOWER.broken = True
        self.assertEqual(self.finish(worker, 3), ('no sensor readings', 0))

    def test_stop_and_pause(self):
        worker = self.follow(piece(0, 0, 9, 0), mode='dark_line')
        time.sleep(0.3)
        self.robot.pause()
        time.sleep(0.2)
        before = self.robot.where()
        time.sleep(0.3)
        self.assertEqual(self.robot.where(), before)
        self.robot.resume()
        time.sleep(0.2)
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.moving or self.robot.is_shutdown)

    def test_refuses(self):
        self.robot = robot = DrivingRobot()
        robot.LINE_FOLLOWER = FakeLineFollower(robot, lambda x, y: 1)
        self.addCleanup(robot.stop_task)
        for wrong in ({'at_junction': 'up'}, {'speed': 0}):
            with self.assertRaises(ValueError):
                robot.follow_line_sensors(**wrong)
        robot.BEHAVIOURS = {**BEHAVIOURS, 'follows_line': FollowsLine}
        worker = robot.play_behaviours(['stay_within_quadrant', 'follows_line'])
        worker.join(2)
        self.assertIn('stay_within_quadrant is playing', robot.run_state()['last']['result'])
        self.assertFalse(robot.distance_driven)
        robot.LINE_FOLLOWER.available = False
        with self.assertRaisesRegex(RuntimeError, "can't follow a line"):
            robot.follow_line_sensors()


if __name__ == '__main__':
    unittest.main()
