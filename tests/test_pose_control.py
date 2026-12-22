# Tests pose_control with the pretend robot from test_avoid_obstacles and a pretend camera whose pose detector reports
# whatever signal the test sets. Nothing is sent to the real robot.
# Run from the project folder:   python3 -m unittest discover tests
import os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot

FRAME_TIME = 1 / 15
ALL_GESTURES = ['left_arm_up', 'right_arm_up', 'both_arms_up', 'arms_out', 'fallen']


class PoseDetector():
    def __init__(self):
        self.watch_gestures = list(ALL_GESTURES)


class PoseCamera():
    """Sees one person, 2 m away, making the gestures in self.gestures (None = nobody in view)."""
    def __init__(self):
        self.status, self.on, self.colours = "Running", [], []
        self.detectors = {'detect_pose': PoseDetector()}
        self.gestures = None
        self.stale = False   # the model has stopped producing results
        self.flicker = None  # a gesture shown in one picture only
    def get_detectors(self): return list(self.on)
    def set_detectors(self, names): self.on = list(names)
    def add_detector(self, name):
        if name not in self.on: self.on.append(name)
    def remove_detector(self, name):
        if name in self.on: self.on.remove(name)
    def get_detection_colours(self): return list(self.colours)
    def set_detection_colours(self, colours): self.colours = list(colours)
    def set_pose_gestures(self, gestures=None):
        self.detectors['detect_pose'].watch_gestures = list(ALL_GESTURES if gestures is None else gestures)
    def wait_for_detection(self):
        time.sleep(FRAME_TIME)
        if 'detect_pose' not in self.on:
            return {}
        gestures, self.flicker = ([self.flicker] if self.flicker else self.gestures), None
        if gestures is None:
            return {'detect_pose': {'found': False, 'people': [], 'gestures': [], 'time': time.time()}}
        if 'both_arms_up' in gestures: # as the real detector reports it
            gestures = ['left_arm_up', 'right_arm_up', 'both_arms_up']
        watched = [g for g in gestures if g in self.detectors['detect_pose'].watch_gestures]
        person = {'centre': [320, 240], 'size': 0.6, 'gestures': watched}
        return {'detect_pose': {'found': True, 'people': [person], 'gestures': watched,
                                'time': time.time() - (5 if self.stale else 0)}}


class PoseRobot(DrivingRobot):
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = PoseCamera()


class PoseControl(unittest.TestCase):
    def play(self, **settings):
        self.robot = robot = PoseRobot()
        self.addCleanup(robot.stop_task)
        self.data, control = {}, robot.pose_control
        robot.pose_control = lambda **kwargs: self.data.update(control(**kwargs))
        self.worker = robot.start_routine('pose_control', **settings)
        time.sleep(0.2)

    def signal(self, *gestures, seconds=1.0):
        """Shows the gestures for a time, then puts the arms down, and returns how far the robot went (x, y)."""
        x0, y0, _ = self.robot.where()
        self.robot.CAMERA.gestures = list(gestures)
        time.sleep(seconds)
        x, y, _ = self.robot.where()
        self.robot.CAMERA.gestures = []
        return x - x0, y - y0

    def test_each_signal_moves_the_right_way(self):
        self.play()
        for gestures, (forward, left) in ((['both_arms_up'], (1, 0)), (['arms_out'], (-1, 0)),
                                          (['left_arm_up'], (0, -1)), (['right_arm_up'], (0, 1))):
            with self.subTest(gestures=gestures):
                dx, dy = self.signal(*gestures)
                self.assertAlmostEqual(dx, forward * 0.17, delta=0.04) # 0.2 m/s, less the start
                self.assertAlmostEqual(dy, left * 0.17, delta=0.04)
                time.sleep(0.8)
        self.assertEqual(self.robot.where()[2], 0) # never turns

    def test_stops_soon_after_the_arm_comes_down(self):
        self.play()
        self.signal('both_arms_up', seconds=1.0)
        time.sleep(0.65) # MOVE_TIME and a picture or two
        self.assertFalse(self.robot.moving)

    def test_stops_when_the_person_goes_out_of_view(self):
        self.play()
        self.robot.CAMERA.gestures = ['right_arm_up']
        time.sleep(0.6)
        self.assertTrue(self.robot.moving)
        self.robot.CAMERA.gestures = None
        time.sleep(0.65)
        self.assertFalse(self.robot.moving)

    def test_stops_when_the_pose_model_stops(self):
        self.play()
        self.robot.CAMERA.gestures = ['arms_out']
        time.sleep(0.6)
        self.robot.CAMERA.stale = True
        time.sleep(0.65)
        self.assertFalse(self.robot.moving)

    def test_one_odd_picture_does_not_move_it(self):
        self.play()
        self.robot.CAMERA.gestures = []
        for _ in range(5):
            self.robot.CAMERA.flicker = 'both_arms_up'
            time.sleep(0.3)
        self.assertEqual(self.robot.distance_driven, 0)
        self.assertFalse(self.robot.moving)

    def test_won_t_move_toward_something_close(self):
        self.play()
        self.robot.lidar.boxes.append((0.3, 0, 0.05)) # the person's legs, just ahead
        dx, _ = self.signal('both_arms_up')
        self.assertEqual(dx, 0)
        dx, _ = self.signal('arms_out') # backing away is still allowed
        self.assertLess(dx, -0.1)

    def test_time_limit_and_cleanup(self):
        self.play(timelimit=3.5)
        self.signal('left_arm_up', seconds=0.6)
        self.signal('left_arm_up', seconds=0.3) # the same signal straight on is the same move
        time.sleep(0.8)
        self.signal('left_arm_up', seconds=0.5) # a new one
        self.signal('right_arm_up', seconds=0.5)
        self.worker.join(2)
        robot = self.robot
        self.assertEqual((self.worker.is_alive(), robot.moving, robot.is_shutdown), (False, False, False))
        self.assertEqual((self.data['result'], self.data['seen']), ('time limit', True))
        self.assertEqual(self.data['moves'], {'both_arms_up': 0, 'arms_out': 0, 'left_arm_up': 2, 'right_arm_up': 1})
        self.assertEqual(robot.CAMERA.on, [])
        self.assertEqual(robot.CAMERA.detectors['detect_pose'].watch_gestures, ALL_GESTURES)

    def test_stop_and_pause(self):
        self.play()
        self.robot.CAMERA.gestures = ['both_arms_up']
        time.sleep(0.4)
        self.assertTrue(self.robot.moving)
        self.robot.pause()
        time.sleep(0.2)
        self.assertFalse(self.robot.moving)
        self.robot.resume()
        time.sleep(0.4)
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        self.worker.join(1)
        self.assertFalse(self.worker.is_alive() or self.robot.moving or self.robot.is_shutdown)

    def test_refuses(self):
        robot = PoseRobot()
        with self.assertRaises(ValueError):
            robot.pose_control(speed=0)
        robot.CAMERA.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "camera isn't running"):
            robot.pose_control()


if __name__ == '__main__':
    unittest.main()
