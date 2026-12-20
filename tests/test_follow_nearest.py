# Tests follow_nearest with the pretend robot and room from test_avoid_obstacles, and a box that moves about.
# Nothing is sent to the real robot. Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot

RADIUS = 0.06 # metres, about the size of an ankle

class FollowNearest(unittest.TestCase):
    def follow(self, *box, half_size=4, **settings):
        self.robot = robot = DrivingRobot(half_size, half_size)
        self.place(*box)
        self.addCleanup(robot.stop_task)
        self.data, follow = {}, robot.follow_nearest
        robot.follow_nearest = lambda **kwargs: self.data.update(follow(**kwargs))
        return robot.start_routine('follow_nearest', **settings)

    def place(self, *box):
        self.box = box
        self.robot.lidar.boxes[:] = [(*box, RADIUS)] if box else []

    def seen(self):
        """How far the box is from the robot's middle (m), and how far off to the left (degrees)."""
        x, y, heading = self.robot.where()
        dx, dy = self.box[0] - x, self.box[1] - y
        off = (math.atan2(dy, dx) - heading + math.pi) % (2 * math.pi) - math.pi
        return math.hypot(dx, dy) - RADIUS, math.degrees(off)

    def settled(self, distance=0.4):
        away, angle = self.seen()
        self.assertAlmostEqual(away, distance, delta=0.06)
        self.assertLess(abs(angle), 12)
        self.assertFalse(self.robot.moving)

    def test_drives_up_to_it_and_stops(self):
        self.follow(1.0, 0)
        time.sleep(6)
        self.settled()

    def test_turns_to_face_it_on_either_side(self):
        for side in (1, -1):
            with self.subTest(side=side):
                self.follow(0.3, 0.5 * side)
                time.sleep(0.5)
                self.assertGreater(self.robot.where()[2] * side, 0)
                time.sleep(4.5)
                self.settled()
                self.robot.stop_task()

    def test_follows_it_round_a_corner(self):
        self.follow(0.6, 0)
        start, furthest = time.monotonic(), 0
        while (t := time.monotonic() - start) < 8: # a quarter of a circle at 0.15 m/s
            angle = t * 0.15 / 0.8
            self.place(0.6 + 0.8 * math.sin(angle), 0.8 * (1 - math.cos(angle)))
            away, off = self.seen()
            self.assertGreater(away, 0.3)
            furthest = max(furthest, away)
            time.sleep(0.02)
        self.assertLess(furthest, 0.8)
        self.assertLess(abs(off), 35)
        time.sleep(4)
        self.settled()

    def test_backs_away(self):
        self.follow(0.3, 0)
        time.sleep(5)
        self.settled()
        self.assertLess(self.robot.where()[0], -0.08)

    def test_does_not_back_into_a_wall(self):
        worker = self.follow(0.3, 0)
        self.robot.lidar.walls[1] = (-1, 0, 0.25) # behind
        time.sleep(1.5)
        self.assertTrue(worker.is_alive())
        self.assertGreater(self.robot.where()[0], -0.06) # at most one scan's worth, until it saw the wall

    def test_waits_for_something_to_follow(self):
        self.follow()
        time.sleep(0.6)
        self.assertFalse(self.robot.moving or self.robot.distance_driven)
        self.place(1.0, 0)
        time.sleep(0.5)
        self.assertTrue(self.robot.moving)
        self.place()
        time.sleep(0.5)
        self.assertFalse(self.robot.moving)

    def test_ignores_things_behind(self):
        self.follow(-0.5, 0)
        time.sleep(0.6)
        self.assertFalse(self.robot.moving)

    def test_time_limit(self):
        worker = self.follow(1.0, 0, timelimit=0.5)
        worker.join(2)
        self.assertEqual((worker.is_alive(), self.robot.moving), (False, False))
        self.assertEqual((self.data['result'], self.data['found']), ('time limit', True))

    def test_lidar_stops_working(self):
        worker = self.follow(1.4, 0)
        time.sleep(0.3)
        self.assertTrue(self.robot.moving)
        self.robot.lidar.broken = True
        time.sleep(0.2)
        self.assertFalse(self.robot.moving)
        worker.join(3)
        self.assertEqual((worker.is_alive(), self.data['result'], self.robot.is_shutdown), (False, 'no lidar readings', False))

    def test_stop_and_pause(self):
        worker = self.follow(1.4, 0)
        time.sleep(0.3)
        self.robot.pause()
        time.sleep(0.2)
        self.assertFalse(self.robot.moving)
        self.robot.resume()
        time.sleep(0.2)
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.moving or self.robot.is_shutdown)

    def test_refuses(self):
        robot = DrivingRobot()
        for wrong in ({'keep_distance': 10}, {'keep_distance': 200}, {'max_speed': 0}, {'search_width': 0}):
            with self.assertRaises(ValueError):
                robot.follow_nearest(**wrong)
        robot.lidar.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "lidar isn't running"):
            robot.follow_nearest()


if __name__ == '__main__':
    unittest.main()
