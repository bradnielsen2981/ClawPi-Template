# Tests the stop_on_palm behaviour with the pretend robot from test_avoid_obstacles and a pretend camera whose hand
# detector reports whatever the test sets. Nothing is sent to the real robot.
# Run from the project folder:   python3 -m unittest discover tests
import os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import Blind, DrivingRobot
from robot_behaviours import BEHAVIOURS

ALL_GESTURES = ['open_palm', 'fist', 'pointing_up', 'thumbs_up', 'thumbs_down', 'victory', 'i_love_you']


class HandDetector():
    def __init__(self):
        self.watch_gestures = list(ALL_GESTURES)


class HandCamera():
    def __init__(self):
        self.status, self.on, self.colours = "Running", [], []
        self.detectors = {'detect_hand': HandDetector()}
        self.gestures = []    # one hand per gesture; None for a hand making no gesture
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
        return self.get_detection_data()
    def get_detection_data(self):
        if 'detect_hand' not in self.on:
            return {}
        watched = self.detectors['detect_hand'].watch_gestures
        hands = [{'gesture': g if g in watched else None, 'centre': [320, 240]} for g in self.gestures]
        return {'detect_hand': {'found': bool(hands), 'hands': hands, 'gestures': [h['gesture'] for h in hands if h['gesture']],
                                'time': time.time() - (5 if self.stale else 0)}}


class PalmRobot(DrivingRobot):
    BEHAVIOURS = {**BEHAVIOURS, 'blind': Blind}
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = HandCamera()
        self.beeps = 0
    def beep(self, frequency=1900, on_time=0.1, off_time=0.1, repeat=1):
        self.beeps += 1


class StopOnPalm(unittest.TestCase):
    def play(self, settings=None):
        self.robot = robot = PalmRobot()
        self.addCleanup(robot.stop_task)
        self.worker = robot.play_behaviours([('stop_on_palm', settings or {}), ('blind', {'speed': 0.1})])
        time.sleep(0.3)
        self.assertTrue(robot.moving)

    def stopped(self):
        return not (self.worker.is_alive() or self.robot.is_busy or self.robot.moving)

    def test_a_held_palm_stops_everything(self):
        self.play()
        self.robot.CAMERA.gestures = ['open_palm']
        time.sleep(0.4)
        self.assertTrue(self.robot.moving) # not held long enough yet
        self.worker.join(0.5)
        self.assertTrue(self.stopped())
        self.assertEqual(self.robot.beeps, 1)
        self.assertFalse(self.robot.is_shutdown)

    def test_it_stops_a_routine_that_joined_in(self):
        self.play()
        routine = self.robot.start_routine('wander', timelimit=30)
        time.sleep(0.5)
        self.assertEqual(self.robot.run_state()['in_control'], 'wander')
        self.robot.CAMERA.gestures = ['open_palm']
        routine.join(1.5)
        self.worker.join(0.5)
        self.assertFalse(routine.is_alive())
        self.assertTrue(self.stopped())

    def test_a_palm_waved_past_does_not_count(self):
        self.play()
        for _ in range(4):
            self.robot.CAMERA.gestures = ['open_palm']
            time.sleep(0.3)
            self.robot.CAMERA.gestures = [None]
            time.sleep(0.2)
        self.assertTrue(self.worker.is_alive() and self.robot.moving)

    def test_any_hand_counts(self):
        self.play()
        self.robot.CAMERA.gestures = ['fist', 'open_palm'] # the palm isn't the nearest hand
        self.worker.join(1)
        self.assertTrue(self.stopped())

    def test_other_gestures_and_old_results_do_nothing(self):
        self.play()
        self.robot.CAMERA.gestures = ['fist', 'victory']
        time.sleep(0.8)
        self.robot.CAMERA.gestures, self.robot.CAMERA.stale = ['open_palm'], True
        time.sleep(0.8)
        self.assertTrue(self.worker.is_alive() and self.robot.moving)

    def test_turns_the_detector_on_and_watches_for_palms(self):
        robot = PalmRobot()
        robot.CAMERA.set_hand_gestures(['victory']) # e.g. left like this by something else
        self.robot = robot
        self.addCleanup(robot.stop_task)
        self.worker = robot.play_behaviours([('stop_on_palm', {'hold_seconds': 0}), ('blind', {})])
        time.sleep(0.2)
        self.assertIn('detect_hand', robot.CAMERA.on)
        self.assertEqual(robot.CAMERA.detectors['detect_hand'].watch_gestures, ['victory', 'open_palm'])
        robot.CAMERA.gestures = ['open_palm']
        self.worker.join(0.5)
        self.assertTrue(self.stopped())

    def test_refuses(self):
        with self.assertRaises(ValueError):
            PalmRobot().play_behaviours([('stop_on_palm', {'hold_seconds': -1})])


if __name__ == '__main__':
    unittest.main()
