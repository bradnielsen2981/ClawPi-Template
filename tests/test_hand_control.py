# Tests hand_control with the pretend robot from test_avoid_obstacles and a pretend camera that sees one hand, held
# in a fixed direction: where it appears in the picture depends on where the camera points. The test sets the hand's
# gesture and pinch. Nothing is sent to the real robot. Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, threading, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot

WIDTH, HEIGHT = 640, 480
FOCAL = WIDTH / 2 / math.tan(math.radians(32.5))
ALL_GESTURES = ['open_palm', 'fist', 'pointing_up', 'thumbs_up', 'thumbs_down', 'victory', 'i_love_you']


class HandDetector():
    def __init__(self):
        self.watch_gestures = list(ALL_GESTURES)


class HandCamera():
    def __init__(self):
        self.status, self.on, self.colours = "Running", [], []
        self.detectors = {'detect_hand': HandDetector()}
        self.hand = None        # (left, up) in degrees from straight ahead, or None for no hand
        self.gesture, self.pinch = None, 0.5
        self.pan = self.tilt = 0 # where the camera really points (it gets there MOVE_TIME after being told)
        self.stale = False
    def get_detectors(self): return list(self.on)
    def set_detectors(self, names): self.on = list(names)
    def add_detector(self, name):
        if name not in self.on: self.on.append(name)
    def remove_detector(self, name):
        if name in self.on: self.on.remove(name)
    def get_detection_colours(self): return list(self.colours)
    def set_detection_colours(self, colours): self.colours = list(colours)
    def set_hand_gestures(self, gestures=None):
        self.detectors['detect_hand'].watch_gestures = list(ALL_GESTURES if gestures is None else gestures)
    def wait_for_detection(self):
        time.sleep(1 / 15)
        if 'detect_hand' not in self.on:
            return {}
        now = time.time() - (5 if self.stale else 0)
        x, y = self.in_picture() if self.hand else (None, None)
        if x is None or not (0 <= x < WIDTH and 0 <= y < HEIGHT):
            return {'detect_hand': {'found': False, 'hands': [], 'gestures': [], 'time': now}}
        gesture = self.gesture if self.gesture in self.detectors['detect_hand'].watch_gestures else None
        hand = {'centre': [int(x), int(y)], 'gesture': gesture, 'pinch': self.pinch, 'size': 0.3}
        return {'detect_hand': {'found': True, 'hands': [hand], 'gestures': [gesture] if gesture else [], 'time': now}}
    def in_picture(self):
        left, up = self.hand
        return (WIDTH / 2 - FOCAL * math.tan(math.radians(left - self.pan)),
                HEIGHT / 2 - FOCAL * math.tan(math.radians(up - self.tilt)))


class ClawRobot(DrivingRobot):
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = HandCamera()
        self.camera_pan, self.camera_tilt = 0, 0
        self.claw, self.lift = [], []
    def set_camera(self, pan=0.0, tilt=0.0, duration=0.5, wait=False):
        def moved():
            time.sleep(duration)
            self.CAMERA.pan, self.CAMERA.tilt = pan, tilt
        threading.Thread(target=moved, daemon=True).start()
    def set_claw(self, amount, duration=0.5, wait=True):
        self.assertion_no_wait(wait)
        self.claw.append(amount)
    def set_lift(self, amount, duration=0.5, wait=True):
        self.assertion_no_wait(wait)
        self.lift.append(amount)
    def assertion_no_wait(self, wait):
        if wait:
            raise AssertionError("the routine must not wait for the claw")


class HandControl(unittest.TestCase):
    def play(self, hand=(0, 0), **settings):
        self.robot = robot = ClawRobot()
        robot.CAMERA.hand = hand
        self.addCleanup(robot.stop_task)
        self.data, control = {}, robot.hand_control
        robot.hand_control = lambda **kwargs: self.data.update(control(**kwargs))
        self.worker = robot.start_routine('hand_control', **settings)
        time.sleep(0.2)

    def show(self, gesture, seconds=0.5):
        self.robot.CAMERA.gesture = gesture
        time.sleep(seconds)

    def test_gestures_open_close_raise_and_lower(self):
        self.play()
        self.show('open_palm')
        self.show('fist')
        self.show('thumbs_up')
        self.show('thumbs_down')
        self.assertEqual((self.robot.claw, self.robot.lift), ([1.0, 0.0], [1.0, 0.0]))
        self.assertFalse(self.robot.moving or self.robot.distance_driven) # the wheels never move

    def test_holding_a_signal_obeys_it_once(self):
        self.play()
        self.show('fist', 1.5)
        self.assertEqual(self.robot.claw, [0.0])
        self.show(None)
        self.show('fist')
        self.assertEqual(self.robot.claw, [0.0, 0.0]) # shown again after a rest: obeyed again

    def test_a_passing_shape_is_ignored(self):
        self.play()
        for _ in range(4): # a fist for about one picture at a time, between open palms
            self.show('fist', 1 / 15)
            self.show('open_palm', 0.4)
        self.assertEqual(self.robot.claw, [1.0])

    def test_pinch_moves_the_claw_in_proportion(self):
        self.play(claw_from='pinch')
        for pinch in (0.0, 1.0, 0.5):
            self.robot.CAMERA.pinch = pinch
            time.sleep(1.0)
            self.assertAlmostEqual(self.robot.claw[-1], pinch, delta=0.06)
        sent = len(self.robot.claw)
        time.sleep(0.6)
        self.assertEqual(len(self.robot.claw), sent) # a steady pinch sends nothing more
        self.show('fist') # gestures don't work the claw in pinch mode, but the lift still works
        self.show('thumbs_up')
        self.assertEqual((len(self.robot.claw), self.robot.lift), (sent, [1.0]))

    def test_camera_follows_the_hand(self):
        self.play(hand=(20, -12))
        time.sleep(3)
        x, y = self.robot.CAMERA.in_picture()
        self.assertLess(abs(x - WIDTH / 2), 40)
        self.assertLess(abs(y - HEIGHT / 2), 40)
        self.assertGreater(self.robot.camera_pan, 15)
        self.assertLess(self.robot.camera_tilt, -8)

    def test_camera_stays_put_without_tracking(self):
        self.play(hand=(20, 0), track_camera=False)
        time.sleep(1)
        self.assertEqual((self.robot.camera_pan, self.robot.camera_tilt), (0, 0))

    def test_victory_finishes_and_puts_things_back(self):
        self.play(hand=(15, 0))
        time.sleep(1)
        self.show('victory')
        self.worker.join(1)
        robot = self.robot
        self.assertEqual((self.worker.is_alive(), self.data['result'], self.data['seen']), (False, 'victory', True))
        self.assertEqual((robot.camera_pan, robot.camera_tilt, robot.CAMERA.on), (0, 0, []))
        self.assertEqual(robot.CAMERA.detectors['detect_hand'].watch_gestures, ALL_GESTURES)
        self.assertEqual(self.data['signals']['victory'], 1)

    def test_no_hand_or_old_results_do_nothing(self):
        self.play(hand=None)
        self.show('fist')
        self.robot.CAMERA.hand, self.robot.CAMERA.stale = (20, 0), True
        self.show('fist')
        self.assertEqual((self.robot.claw, self.robot.camera_pan), ([], 0))

    def test_time_limit(self):
        self.play(timelimit=0.8)
        self.worker.join(2)
        self.assertEqual((self.worker.is_alive(), self.data['result'], self.robot.is_shutdown), (False, 'time limit', False))

    def test_stop_leaves_the_camera_where_it_is(self):
        self.play(hand=(20, 0))
        time.sleep(1.5)
        self.robot.stop_task()
        self.worker.join(1)
        self.assertFalse(self.worker.is_alive() or self.robot.is_shutdown)
        self.assertGreater(self.robot.camera_pan, 10)

    def test_refuses(self):
        robot = ClawRobot()
        with self.assertRaises(ValueError):
            robot.hand_control(claw_from='voice')
        robot.CAMERA.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "camera isn't running"):
            robot.hand_control()


if __name__ == '__main__':
    unittest.main()
