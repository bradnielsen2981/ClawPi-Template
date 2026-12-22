# Tests follow_line_camera with the pretend robot from test_avoid_obstacles and a pretend camera that sees a line of
# tape on the floor: it works out where the tape crosses the line detector's three strips from the robot's position
# and the camera's tilt, and combines them into a steering angle the way detect_line does.
# Nothing is sent to the real robot. Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, threading, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot

WIDTH, HEIGHT = 640, 480
FOCAL = WIDTH / 2 / math.tan(math.radians(32.5)) # pixels, for a 65 degree wide view
CAMERA_HEIGHT = 0.12  # metres above the floor
CAMERA_AHEAD = 0.08   # metres in front of the robot's middle
STRIPS = ((0.925, 0.7), (0.825, 0.2), (0.725, 0.1)) # detect_line's strips: (middle as a fraction of height, weight)
FRAME_TIME = 1 / 15


class LineDetector():
    def __init__(self):
        self.colour, self.find_line, self.find_crossing = 'black', True, True


class LineCamera():
    """Sees a path of tape (a list of (x, y) points on the floor), and optionally a crossing (x, y)."""
    def __init__(self, robot):
        self.robot, self.status = robot, "Running"
        self.on, self.colours = [], []
        self.detectors = {'detect_line': LineDetector()}
        self.path, self.crossing = [], None
        self.tilt = 0
    def get_detectors(self): return list(self.on)
    def set_detectors(self, names): self.on = list(names)
    def add_detector(self, name):
        if name not in self.on: self.on.append(name)
    def remove_detector(self, name):
        if name in self.on: self.on.remove(name)
    def get_detection_colours(self): return list(self.colours)
    def set_detection_colours(self, colours): self.colours = list(colours)
    def set_line_detection_colour(self, colour): self.detectors['detect_line'].colour = colour
    def set_line_detection_options(self, lines=True, crossings=True):
        detector = self.detectors['detect_line']
        detector.find_line, detector.find_crossing = bool(lines), bool(crossings)
    def wait_for_detection(self):
        time.sleep(FRAME_TIME)
        return {'detect_line': self.see()} if 'detect_line' in self.on else {}

    def to_robot(self, point):
        """(ahead, left) of the camera, in metres, for a point on the floor."""
        x, y, heading = self.robot.where()
        dx, dy = point[0] - x, point[1] - y
        return dx * math.cos(heading) + dy * math.sin(heading) - CAMERA_AHEAD, -dx * math.sin(heading) + dy * math.cos(heading)

    def pixel(self, ahead, left):
        """(x, y) in the picture of a point on the floor, or None if it is out of view."""
        down = math.radians(-self.tilt)
        depth = ahead * math.cos(down) + CAMERA_HEIGHT * math.sin(down) # along the camera's view
        if depth <= 0.01:
            return None
        below = CAMERA_HEIGHT * math.cos(down) - ahead * math.sin(down)
        x, y = WIDTH / 2 - FOCAL * left / depth, HEIGHT / 2 + FOCAL * below / depth
        return (x, y) if 0 <= x < WIDTH and 0 <= y < HEIGHT else None

    def ahead_at_row(self, row):
        """How far ahead of the camera the floor is, at a row of the picture."""
        below = math.radians(-self.tilt) + math.atan((row - HEIGHT / 2) / FOCAL)
        return CAMERA_HEIGHT / math.tan(below) if below > 0.01 else None

    def see(self):
        result = {'found': False}
        points, total, weights = [], 0.0, 0.0
        robot_path = [self.to_robot(p) for p in self.path]
        for middle, weight in STRIPS if self.robot.camera_tilt == self.tilt else (): # not while moving
            ahead = self.ahead_at_row(middle * HEIGHT)
            if ahead is None:
                continue
            crossings = [] # where the tape crosses this strip, as (left)
            for (a1, l1), (a2, l2) in zip(robot_path, robot_path[1:]):
                if (a1 - ahead) * (a2 - ahead) <= 0 and a1 != a2:
                    crossings.append(l1 + (l2 - l1) * (ahead - a1) / (a2 - a1))
            seen = [self.pixel(ahead, left) for left in crossings]
            seen = [p for p in seen if p]
            if seen:
                x = min(seen, key=lambda p: abs(p[0] - WIDTH / 2))[0] # the nearest the middle
                points.append((int(x), int(middle * HEIGHT)))
                total, weights = total + x * weight, weights + weight
        if points:
            centre = total / weights
            result = {'found': True, 'angle': round(math.degrees(-math.atan((centre - WIDTH / 2) / (HEIGHT / 2))), 1),
                      'offset': int(centre - WIDTH / 2), 'points': points, 'time': time.time()}
        crossing = self.crossing and self.detectors['detect_line'].find_crossing and self.pixel(*self.to_robot(self.crossing))
        if crossing:
            result.update({'found': True, 'time': time.time(), 'points': result.get('points', []),
                           'crossing': {'found': True, 'x': int(crossing[0]), 'y': int(crossing[1]), 'time': time.time()}})
        return result


class CameraRobot(DrivingRobot):
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = LineCamera(self)
        self.camera_pan, self.camera_tilt = 0, 0
    def set_camera(self, pan=0.0, tilt=0.0, duration=0.5, wait=False):
        def moved():
            time.sleep(duration)
            self.CAMERA.tilt = tilt
        threading.Thread(target=moved, daemon=True).start()


def circle(cx, cy, radius, steps=120):
    return [(cx + radius * math.cos(2 * math.pi * i / steps), cy + radius * math.sin(2 * math.pi * i / steps))
            for i in range(steps + 1)]


class FollowLineCamera(unittest.TestCase):
    def follow(self, path, crossing=None, start=(0, 0, 0), **settings):
        self.robot = robot = CameraRobot()
        robot._pose = list(start)
        robot.CAMERA.path, robot.CAMERA.crossing = path, crossing
        self.addCleanup(robot.stop_task)
        self.data, follow = {}, robot.follow_line_camera
        robot.follow_line_camera = lambda **kwargs: self.data.update(follow(**kwargs))
        return robot.start_routine('follow_line_camera', **settings)

    def test_steers_onto_a_straight_line_from_either_side(self):
        for side in (1, -1):
            with self.subTest(side=side):
                self.follow([(-1, 0), (3, 0)], start=(0, -0.06 * side, 0))
                time.sleep(4)
                x, y, heading = self.robot.where()
                self.assertLess(abs(y), 0.015)
                self.assertLess(abs(heading), 0.1)
                self.assertGreater(x, 0.35)
                self.assertTrue(self.robot.moving)
                self.robot.stop_task()

    def test_follows_a_curve(self):
        radius = 0.6 # a gentle curve: about a 1.2 m circle of tape
        self.follow(circle(0, radius, radius), start=(0, 0, 0))
        start, furthest_off = time.monotonic(), 0
        while time.monotonic() - start < 12:
            x, y, _ = self.robot.where()
            furthest_off = max(furthest_off, abs(math.hypot(x, y - radius) - radius))
            time.sleep(0.05)
        self.assertLess(furthest_off, 0.05)
        self.assertGreater(self.robot.distance_driven, 1.0)
        self.assertTrue(self.robot.moving)

    def test_stops_and_gives_up_when_the_line_ends(self):
        worker = self.follow([(-1, 0), (0.4, 0)])
        time.sleep(2)
        self.assertFalse(self.robot.moving)
        self.assertLess(self.robot.where()[0], 0.4)
        worker.join(3)
        self.assertEqual((worker.is_alive(), self.data['result'], self.data['found']), (False, 'line lost', True))

    def test_waits_for_something_in_the_way(self):
        worker = self.follow([(-1, 0), (3, 0)], timelimit=7.5)
        self.robot.lidar.boxes.append((0.8, 0, 0.05))
        time.sleep(5)
        x = self.robot.where()[0]
        self.assertFalse(self.robot.moving)
        self.assertGreater(0.8 - 0.05 - x, 0.2) # stopped short of it
        self.robot.lidar.boxes.clear()
        time.sleep(1.5)
        self.assertTrue(self.robot.moving)
        self.assertTrue(worker.is_alive())
        worker.join(3)
        self.assertEqual((self.data['result'], self.data['obstacle_stops']), ('time limit', 1))

    def test_stops_at_a_crossing_if_asked(self):
        worker = self.follow([(-1, 0), (3, 0)], crossing=(0.7, 0), stop_at_crossing=True)
        worker.join(8)
        x = self.robot.where()[0]
        self.assertEqual((worker.is_alive(), self.data['result'], self.robot.moving), (False, 'crossing', False))
        self.assertGreater(x, 0.35) # the camera sees the floor from about 0.2 m ahead of the robot's middle
        self.assertLess(x, 0.5)

    def test_drives_over_a_crossing_otherwise(self):
        self.follow([(-1, 0), (3, 0)], crossing=(0.5, 0))
        time.sleep(5)
        self.assertGreater(self.robot.where()[0], 0.6)
        self.assertTrue(self.robot.moving)

    def test_camera_and_detector_put_back(self):
        worker = self.follow([(-1, 0), (3, 0)], timelimit=1.5, colour='blue')
        time.sleep(0.8)
        camera = self.robot.CAMERA
        detector = camera.detectors['detect_line']
        self.assertEqual((self.robot.camera_tilt, detector.colour, detector.find_crossing), (-18, 'blue', False))
        worker.join(3)
        self.assertEqual((worker.is_alive(), self.data['result'], self.robot.moving), (False, 'time limit', False))
        self.assertEqual((camera.on, self.robot.camera_tilt), ([], 0))
        self.assertEqual((detector.colour, detector.find_line, detector.find_crossing), ('black', True, True))

    def test_stop_and_pause(self):
        worker = self.follow([(-1, 0), (3, 0)])
        time.sleep(1)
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
        for wrong in ({'speed': 0}, {'stop_distance': -1}):
            with self.assertRaises(ValueError):
                robot.follow_line_camera(**wrong)
        robot.lidar.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "lidar isn't running"):
            robot.follow_line_camera()
        robot.CAMERA.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "camera isn't running"):
            robot.follow_line_camera(stop_distance=0)

    def test_without_the_lidar(self):
        self.follow([(-1, 0), (3, 0)], stop_distance=0)
        self.robot.lidar.status = "Fail"
        time.sleep(2)
        self.assertTrue(self.robot.moving)


if __name__ == '__main__':
    unittest.main()
