# Tests the fall_alert behaviour with the pretend robot from test_avoid_obstacles and a pretend camera whose pose
# detector reports whatever the test sets: someone standing, someone lying down, or nobody.
# Nothing is sent to the real robot. Run from the project folder:   python3 -m unittest discover tests
import os, sys, time, unittest, unittest.mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import Blind, DrivingRobot
from robot_behaviours import BEHAVIOURS

ALL_GESTURES = ['left_arm_up', 'right_arm_up', 'both_arms_up', 'arms_out', 'fallen']


class PoseDetector():
    def __init__(self):
        self.watch_gestures = list(ALL_GESTURES)


class PoseCamera():
    def __init__(self):
        self.status, self.on, self.colours = "Running", [], []
        self.detectors = {'detect_pose': PoseDetector()}
        self.person = None   # None = nobody, 'standing' or 'lying'
        self.stale = False   # the model has stopped producing results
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
        time.sleep(1 / 15)
        return self.get_detection_data()
    def get_detection_data(self):
        if 'detect_pose' not in self.on:
            return {}
        if self.person is None:
            return {'detect_pose': {'found': False, 'people': [], 'gestures': [], 'time': time.time()}}
        watched = self.detectors['detect_pose'].watch_gestures
        gestures = ['fallen'] if self.person == 'lying' and 'fallen' in watched else []
        return {'detect_pose': {'found': True, 'people': [{'gestures': gestures}], 'gestures': gestures,
                                'time': time.time() - (5 if self.stale else 0)}}


class SoundCheck():
    def __init__(self): self.said = []
    def say(self, text, block=False, voice=None, force=False): self.said.append((text, force))


class AlertRobot(DrivingRobot):
    BEHAVIOURS = {**BEHAVIOURS, 'blind': Blind}
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = PoseCamera()
        self.SOUND = SoundCheck()
        self.beeps, self.faces = [], []
    def beep(self, frequency=1900, on_time=0.1, off_time=0.1, repeat=1): self.beeps.append(repeat)
    def show_emotion(self, emotion='happy', seconds=None): self.faces.append(emotion)


class FallAlert(unittest.TestCase):
    def play(self, settings=None, goal=False):
        self.robot = robot = AlertRobot()
        self.addCleanup(robot.stop_task)
        chosen = [('fall_alert', settings or {})] + ([('blind', {'speed': 0.1})] if goal else [])
        self.worker = robot.play_behaviours(chosen)
        time.sleep(0.2)

    def alerts(self):
        return len(self.robot.beeps)

    def test_lying_down_sets_it_off_once(self):
        self.play()
        self.robot.CAMERA.person = 'lying'
        time.sleep(1.7)
        self.assertEqual(self.alerts(), 0) # not yet: hold_seconds is 2
        time.sleep(0.6)
        self.assertEqual(self.alerts(), 1)
        self.assertEqual((self.robot.beeps, self.robot.faces), ([3], ['crying']))
        self.assertEqual(self.robot.SOUND.said, [("Are you all right?", True)]) # spoken even with the voice off
        time.sleep(1.5)
        self.assertEqual(self.alerts(), 1) # still lying there: once is enough

    @unittest.mock.patch('robot_behaviours.fall_alert.QUIET_TIME', 1.5)
    def test_standing_up_resets_it_after_the_quiet_time(self):
        self.play({'hold_seconds': 0.3})
        camera = self.robot.CAMERA
        camera.person = 'lying'
        time.sleep(0.6)
        self.assertEqual(self.alerts(), 1)
        camera.person = 'standing'
        time.sleep(0.3)
        camera.person = 'lying'
        time.sleep(0.5)
        self.assertEqual(self.alerts(), 1) # a second fall, but in the quiet time
        time.sleep(0.6)
        self.assertEqual(self.alerts(), 2) # still lying there once the quiet time is over: it had stood up
        time.sleep(1.8)
        self.assertEqual(self.alerts(), 2) # hasn't stood up since

    def test_losing_sight_of_them_is_not_standing_up(self):
        with unittest.mock.patch('robot_behaviours.fall_alert.QUIET_TIME', 0):
            self.play({'hold_seconds': 0.3})
            self.robot.CAMERA.person = 'lying'
            time.sleep(0.6)
            self.robot.CAMERA.person = None # the model lost them on the floor
            time.sleep(0.3)
            self.robot.CAMERA.person = 'lying'
            time.sleep(0.8)
        self.assertEqual(self.alerts(), 1)

    def test_a_short_lie_down_does_not_count(self):
        self.play()
        for _ in range(3):
            self.robot.CAMERA.person = 'lying'
            time.sleep(1.2)
            self.robot.CAMERA.person = 'standing'
            time.sleep(0.3)
        self.assertEqual(self.alerts(), 0)

    def test_nobody_or_old_results_do_nothing(self):
        self.play({'hold_seconds': 0.3})
        time.sleep(0.6)
        self.robot.CAMERA.person, self.robot.CAMERA.stale = 'lying', True
        time.sleep(0.6)
        self.assertEqual(self.alerts(), 0)

    def test_runs_alongside_a_goal_without_stopping_it(self):
        self.play({'hold_seconds': 0.3}, goal=True)
        self.robot.CAMERA.person = 'lying'
        time.sleep(0.8)
        self.assertEqual(self.alerts(), 1)
        self.assertEqual(self.robot.run_state()['in_control'], 'blind')
        self.assertTrue(self.robot.moving)

    def test_turns_the_pose_detector_on_and_watches_for_falls(self):
        robot = AlertRobot()
        robot.CAMERA.set_pose_gestures(['left_arm_up']) # e.g. left like this by pose_control
        self.robot = robot
        self.addCleanup(robot.stop_task)
        robot.play_behaviours([('fall_alert', {'hold_seconds': 0.3, 'say': False})])
        time.sleep(0.2)
        self.assertIn('detect_pose', robot.CAMERA.on)
        self.assertEqual(robot.CAMERA.detectors['detect_pose'].watch_gestures, ['left_arm_up', 'fallen'])
        robot.CAMERA.person = 'lying'
        time.sleep(0.6)
        self.assertEqual((self.alerts(), robot.SOUND.said), (1, []))

    def test_refuses(self):
        robot = AlertRobot()
        with self.assertRaises(ValueError):
            robot.play_behaviours([('fall_alert', {'hold_seconds': -1})])


if __name__ == '__main__':
    unittest.main()
