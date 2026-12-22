# Tests follow_colour with the pretend robot from test_avoid_obstacles and a pretend camera that sees a ball on the
# floor: where it appears in the picture, and how big, comes from the robot's position and the camera's tilt.
# Nothing is sent to the real robot. Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot

WIDTH, HEIGHT = 640, 480
FOCAL = WIDTH / 2 / math.tan(math.radians(32.5)) # pixels, for a 65 degree wide view
CAMERA_HEIGHT = 0.12  # metres above the floor
BALL = 0.035          # the ball's radius in metres
FRAME_TIME = 1 / 15   # the real camera gives about 15 pictures a second


class BallCamera():
    """Sees one ball, if it is in view, as detect_colour would report it."""
    def __init__(self, robot):
        self.robot, self.status = robot, "Running"
        self.on, self.colours = [], []
        self.ball = None # (x, y) on the floor, in metres
        self.tilt = 0    # degrees, positive = up
    def get_detectors(self): return list(self.on)
    def set_detectors(self, names): self.on = list(names)
    def add_detector(self, name):
        if name not in self.on: self.on.append(name)
    def remove_detector(self, name):
        if name in self.on: self.on.remove(name)
    def get_detection_colours(self): return list(self.colours)
    def set_detection_colours(self, colours): self.colours = list(colours)
    def add_detection_colour(self, colour): self.colours.append(colour)
    def wait_for_detection(self):
        time.sleep(FRAME_TIME)
        if 'detect_colour' not in self.on:
            return {}
        return {'detect_colour': {colour: self.see() for colour in self.colours if colour == 'red'}}

    def where_in_picture(self):
        """(x, y, radius) in pixels, or None if the ball is behind the camera."""
        x, y, heading = self.robot.where()
        dx, dy = self.ball[0] - x, self.ball[1] - y
        ahead = dx * math.cos(heading) + dy * math.sin(heading)
        left = -dx * math.sin(heading) + dy * math.cos(heading)
        if ahead <= 0.02:
            return None
        down = math.atan2(CAMERA_HEIGHT - BALL, math.hypot(ahead, left)) + math.radians(self.tilt)
        return (WIDTH / 2 - FOCAL * left / ahead, HEIGHT / 2 + FOCAL * math.tan(down),
                FOCAL * BALL / math.hypot(ahead, left))

    def see(self):
        seen = self.ball and self.where_in_picture()
        if not seen:
            return {'found': False}
        x, y, r = seen
        left, right = max(x - r, 0), min(x + r, WIDTH)   # the parts inside the picture
        top, bottom = max(y - r, 0), min(y + r, HEIGHT)
        if right - left < 4 or bottom - top < 4:
            return {'found': False}
        area = math.pi * r * r * (right - left) * (bottom - top) / (4 * r * r)
        rect = [[int((left + right) / 2), int((top + bottom) / 2)], [int(right - left), int(bottom - top)], 0]
        return {'found': True, 'area': int(area), 'rect': rect, 'time': time.time()}


class CameraRobot(DrivingRobot):
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = BallCamera(self)
        self.leds = []
        self.camera_pan, self.camera_tilt = 0, 0
    def set_camera(self, pan=0.0, tilt=0.0, duration=0.5, wait=False):
        self.CAMERA.tilt = tilt
    def set_led_colour(self, colour=None):
        self.leds.append(colour)


class FollowColour(unittest.TestCase):
    def follow(self, *ball, **settings):
        self.robot = robot = CameraRobot()
        robot.CAMERA.ball = ball or None
        self.addCleanup(robot.stop_task)
        self.data, follow = {}, robot.follow_colour
        robot.follow_colour = lambda **kwargs: self.data.update(follow(**kwargs))
        return robot.start_routine('follow_colour', **settings)

    def seen(self):
        """How far the ball is from the robot's middle (m), and how far off to the left (degrees)."""
        x, y, heading = self.robot.where()
        bx, by = self.robot.CAMERA.ball
        off = (math.atan2(by - y, bx - x) - heading + math.pi) % (2 * math.pi) - math.pi
        return math.hypot(bx - x, by - y), math.degrees(off)

    def keeps(self, keep_area=0.08):
        """The distance from the camera (on the floor) at which the ball fills keep_area of the picture."""
        return FOCAL * BALL * math.sqrt(math.pi / (keep_area * WIDTH * HEIGHT))

    def settled(self, keep_area=0.08):
        away, angle = self.seen()
        self.assertAlmostEqual(away, self.keeps(keep_area), delta=0.05)
        self.assertLess(abs(angle), 5)
        self.assertFalse(self.robot.moving)

    def test_drives_up_to_it_and_stops(self):
        self.follow(0.8, 0)
        time.sleep(6)
        self.settled()
        self.assertLess(self.robot.CAMERA.tilt, 0) # looked down at it as it came near

    def test_further_away_with_a_smaller_keep_area(self):
        self.follow(0.3, 0, keep_area=0.02)
        time.sleep(5)
        self.settled(keep_area=0.02)

    def test_turns_to_face_it_on_either_side(self):
        for side in (1, -1):
            with self.subTest(side=side):
                self.follow(0.6, 0.25 * side)
                time.sleep(0.5)
                self.assertGreater(self.robot.where()[2] * side, 0)
                time.sleep(5)
                self.settled()
                self.robot.stop_task()

    def test_backs_away_when_it_comes_too_close(self):
        self.follow(0.13, 0)
        time.sleep(4)
        self.settled()
        self.assertLess(self.robot.where()[0], -0.02)

    def test_does_not_back_into_a_wall(self):
        worker = self.follow(0.13, 0)
        self.robot.lidar.walls[1] = (-1, 0, 0.25) # behind
        time.sleep(1.5)
        self.assertTrue(worker.is_alive())
        self.assertGreater(self.robot.where()[0], -0.03) # at most one scan's worth, until it saw the wall

    def test_follows_it_when_it_rolls_away(self):
        self.follow(0.5, 0)
        start = time.monotonic()
        while (t := time.monotonic() - start) < 8: # 0.1 m/s, curving left
            angle = t * 0.1 / 1.0
            self.robot.CAMERA.ball = (0.5 + math.sin(angle), 1 - math.cos(angle))
            away, off = self.seen()
            self.assertLess(abs(off), 32) # never out of view
            time.sleep(0.02)
        time.sleep(4)
        self.settled()

    def test_waits_then_searches_on_the_side_it_went(self):
        for side in (1, -1):
            with self.subTest(side=side):
                self.follow(0.5, 0.2 * side)
                time.sleep(1)
                self.robot.CAMERA.ball = None # gone
                time.sleep(0.3)
                self.assertFalse(self.robot.moving)
                heading = self.robot.where()[2]
                time.sleep(2.2)
                self.assertTrue(self.robot.moving)
                self.assertGreater((self.robot.where()[2] - heading) * side, 0.05)
                self.robot.stop_task()

    def test_finds_it_again_by_searching(self):
        self.follow()
        time.sleep(2.5) # searching, turning left
        heading = self.robot.where()[2]
        self.robot.CAMERA.ball = (0.5 * math.cos(heading + 0.9), 0.5 * math.sin(heading + 0.9))
        time.sleep(6)
        self.settled()

    def test_time_limit_and_cleanup(self):
        worker = self.follow(0.6, 0, timelimit=1.5)
        worker.join(3)
        robot = self.robot
        self.assertEqual((worker.is_alive(), robot.moving, robot.is_shutdown), (False, False, False))
        self.assertEqual((self.data['result'], self.data['found']), ('time limit', True))
        self.assertEqual((robot.CAMERA.on, robot.CAMERA.colours, robot.CAMERA.tilt), ([], [], 0)) # put back
        self.assertEqual((robot.leds[0], robot.leds[-1]), ('red', None))

    def test_stop_and_pause(self):
        worker = self.follow(1.0, 0)
        time.sleep(0.4)
        self.assertTrue(self.robot.moving)
        self.robot.pause()
        time.sleep(0.2)
        self.assertFalse(self.robot.moving)
        self.robot.resume()
        time.sleep(0.3)
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.moving or self.robot.is_shutdown)

    def test_refuses(self):
        robot = CameraRobot()
        for wrong in ({'keep_area': 0}, {'keep_area': 0.9}, {'max_speed': 0}):
            with self.assertRaises(ValueError):
                robot.follow_colour(**wrong)
        robot.CAMERA.lab_colours = {'red': {}, 'green': {}}
        with self.assertRaisesRegex(ValueError, "isn't a calibrated colour"):
            robot.follow_colour(colour='purple')
        robot.CAMERA.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "camera isn't running"):
            robot.follow_colour()


if __name__ == '__main__':
    unittest.main()
