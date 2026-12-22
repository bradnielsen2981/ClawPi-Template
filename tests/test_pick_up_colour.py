# Tests pick_up_colour with the pretend robot from test_avoid_obstacles, a pretend camera that pans and tilts and sees a
# small block on the floor, and a pretend claw that grips the block only if it is between the jaws when they close.
# Nothing is sent to the real robot. Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot
from robot_routines import pick_up_colour as routine

WIDTH, HEIGHT = 640, 480
FOCAL = WIDTH / 2 / math.tan(math.radians(32.5)) # pixels, for a 65 degree wide view
CAMERA_AHEAD = 0.08   # metres from the robot's middle to the camera
CAMERA_HEIGHT = 0.12
BLOCK = 0.03          # metres along each side
# Where the jaws are, from the robot's middle (ahead, left): where the block is when it reaches PICK_Y at AIM_X
JAWS = (0.248, -0.0153)
JAWS_REACH = (0.03, 0.025) # how far off that the block can be and still be gripped


class BlockCamera():
    def __init__(self, robot):
        self.robot, self.status = robot, "Running"
        self.on, self.colours = [], []
        self.block = None        # (x, y) on the floor
        self.held = False
        self.pan = self.tilt = 0
    def get_detectors(self): return list(self.on)
    def set_detectors(self, names): self.on = list(names)
    def add_detector(self, name):
        if name not in self.on: self.on.append(name)
    def remove_detector(self, name):
        if name in self.on: self.on.remove(name)
    def get_detection_colours(self): return list(self.colours)
    def set_detection_colours(self, colours): self.colours = list(colours)
    def wait_for_detection(self):
        time.sleep(1 / 15)
        if 'detect_colour' not in self.on:
            return {}
        return {'detect_colour': {colour: self.see() for colour in self.colours if colour == 'red'}}

    def from_robot(self):
        """The block's (ahead, left) from the robot's middle."""
        x, y, heading = self.robot.where()
        dx, dy = self.block[0] - x, self.block[1] - y
        return dx * math.cos(heading) + dy * math.sin(heading), -dx * math.sin(heading) + dy * math.cos(heading)

    def see(self):
        if self.block is None or self.held:
            return {'found': False}
        ahead, left = self.from_robot()
        ahead -= CAMERA_AHEAD
        pan = math.radians(self.pan) # turn into the camera's own directions
        ahead, left = ahead * math.cos(pan) + left * math.sin(pan), -ahead * math.sin(pan) + left * math.cos(pan)
        down, height = math.radians(-self.tilt), CAMERA_HEIGHT - BLOCK / 2
        depth = ahead * math.cos(down) + height * math.sin(down)
        if depth < 0.03:
            return {'found': False}
        x = WIDTH / 2 - FOCAL * left / depth
        y = HEIGHT / 2 + FOCAL * (height * math.cos(down) - ahead * math.sin(down)) / depth
        size = FOCAL * BLOCK / depth
        if not (0 <= x < WIDTH and 0 <= y < HEIGHT):
            return {'found': False}
        return {'found': True, 'area': int(size * size), 'rect': [[int(x), int(y)], [int(size), int(size)], 0],
                'time': time.time()}


class PickRobot(DrivingRobot):
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = BlockCamera(self)
        self.camera_pan, self.camera_tilt = 0, 0
        self.claw, self.lift, self.leds = [], [], []
        self.slips = 0 # grabs that miss on purpose
    def set_camera(self, pan=0.0, tilt=0.0, duration=0.5, wait=False):
        self.CAMERA.pan, self.CAMERA.tilt = pan, tilt
    def set_led_colour(self, colour=None):
        self.leds.append(colour)
    def set_lift(self, amount, duration=0.5, wait=True):
        self.lift.append(round(amount, 2))
    def set_claw(self, amount, duration=0.5, wait=True):
        self.claw.append(round(amount, 2))
        camera = self.CAMERA
        if amount >= 0.5:
            camera.held = False
        elif camera.block and self.lift and self.lift[-1] < 0.2: # closing, with the claw down
            ahead, left = camera.from_robot()
            if abs(ahead - JAWS[0]) < JAWS_REACH[0] and abs(left - JAWS[1]) < JAWS_REACH[1]:
                if self.slips:
                    self.slips -= 1
                else:
                    camera.held = True


class PickUpColour(unittest.TestCase):
    def pick(self, block, slips=0, start_heading=0, **settings):
        self.robot = robot = PickRobot()
        robot._pose[2] = start_heading
        robot.CAMERA.block, robot.slips = block, slips
        self.addCleanup(robot.stop_task)
        self.data, pick = {}, robot.pick_up_colour
        robot.pick_up_colour = lambda **kwargs: self.data.update(pick(**kwargs))
        return robot.start_routine('pick_up_colour', **settings)

    def picked(self, worker, attempts=1, within=25):
        worker.join(within)
        self.assertFalse(worker.is_alive())
        self.assertEqual((self.data['result'], self.data['attempts'], self.data['holding']), ('picked', attempts, True))
        self.assertTrue(self.robot.CAMERA.held)
        self.assertEqual(self.robot.lift[-1], round(routine.LIFT_HOLD, 2))
        self.assertFalse(self.robot.moving or self.robot.is_shutdown)

    def test_picks_up_a_block_straight_ahead(self):
        self.picked(self.pick((0.8, 0)))
        self.assertEqual(self.robot.claw[0], 1.0) # opened before driving up
        self.assertEqual((self.robot.camera_pan, self.robot.camera_tilt), (0, 0)) # camera back
        self.assertEqual((self.robot.CAMERA.on, self.robot.CAMERA.colours, self.robot.leds[-1]), ([], [], None))

    def test_finds_one_off_to_the_side_with_the_camera(self):
        for side in (1, -1):
            with self.subTest(side=side):
                self.picked(self.pick((0.45, 0.5 * side)))
                self.assertGreater(self.robot.where()[2] * side, 0.5) # turned toward it
                self.robot.stop_task()

    def test_turns_round_to_find_one_behind(self):
        self.picked(self.pick((-0.6, 0.1)), within=45)

    def test_tries_again_after_a_miss(self):
        self.picked(self.pick((0.6, 0), slips=1), attempts=2)
        self.assertEqual(self.robot.claw.count(1.0), 2) # opened again for the second try

    def test_gives_up_after_every_attempt_misses(self):
        worker = self.pick((0.6, 0), slips=5, attempts=2)
        worker.join(30)
        self.assertFalse(worker.is_alive())
        self.assertEqual((self.data['result'], self.data['attempts'], self.data['holding']), ('missed', 2, False))
        self.assertEqual(self.robot.lift[-1], round(routine.LIFT_HOLD, 2)) # claw not left on the floor

    def test_time_limit_with_no_block(self):
        worker = self.pick(None, timelimit=4)
        worker.join(15)
        self.assertFalse(worker.is_alive())
        self.assertEqual((self.data['result'], self.data['attempts']), ('time limit', 0))
        self.assertEqual(self.robot.lift[-1], round(routine.LIFT_HOLD, 2))
        self.assertEqual((self.robot.camera_pan, self.robot.camera_tilt, self.robot.moving), (0, 0, False))

    def test_stop_while_driving_up(self):
        worker = self.pick((1.2, 0))
        start = time.monotonic()
        while not self.robot.moving and time.monotonic() - start < 10:
            time.sleep(0.02)
        time.sleep(0.5)
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        worker.join(2)
        self.assertFalse(worker.is_alive() or self.robot.moving or self.robot.is_shutdown)
        self.assertFalse(self.robot.CAMERA.held)

    def test_refuses(self):
        robot = PickRobot()
        with self.assertRaises(ValueError):
            robot.pick_up_colour(attempts=0)
        robot.CAMERA.lab_colours = {'red': {}}
        with self.assertRaisesRegex(ValueError, "isn't a calibrated colour"):
            robot.pick_up_colour(colour='blue')
        robot.CAMERA.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "camera isn't running"):
            robot.pick_up_colour()

    def test_jaw_numbers_match_the_routine(self):
        """The pretend jaws are where a block on the floor shows at (AIM_X, PICK_Y). Keeps this test honest."""
        robot = PickRobot()
        robot.CAMERA.tilt = routine.CAMERA_TILT
        robot.CAMERA.block = (JAWS[0], JAWS[1])
        (x, y), _, _ = robot.CAMERA.see()['rect']
        self.assertAlmostEqual(x, routine.AIM_X, delta=3)
        self.assertAlmostEqual(y, routine.PICK_Y, delta=3)


if __name__ == '__main__':
    unittest.main()
