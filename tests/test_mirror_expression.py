# Tests the mirror_expression behaviour with the pretend robot from test_avoid_obstacles and a pretend camera whose
# expression detector reports whatever the test sets. Nothing is sent to the real robot.
# Run from the project folder:   python3 -m unittest discover tests
import logging, os, sys, time, unittest, unittest.mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import Blind, DrivingRobot
from robot_behaviours import BEHAVIOURS

ALL_EXPRESSIONS = ['smile', 'mouth_open', 'eyes_closed', 'left_wink', 'right_wink', 'eyebrows_up', 'pucker',
                   'head_left', 'head_right']


class ExpressionDetector():
    def __init__(self):
        self.watch_expressions = list(ALL_EXPRESSIONS)


class FaceCamera():
    def __init__(self):
        self.status, self.on, self.colours = "Running", [], []
        self.detectors = {'detect_expression': ExpressionDetector()}
        self.expressions = None  # None = nobody in view, else the list the face is making
        self.flicker = None      # an expression shown in one result only
        self.stale = False
    def get_detectors(self): return list(self.on)
    def set_detectors(self, names): self.on = list(names)
    def add_detector(self, name):
        if name not in self.on: self.on.append(name)
    def remove_detector(self, name):
        if name in self.on: self.on.remove(name)
    def get_detection_colours(self): return list(self.colours)
    def set_detection_colours(self, colours): self.colours = list(colours)
    def set_expressions(self, expressions=None):
        self.detectors['detect_expression'].watch_expressions = list(ALL_EXPRESSIONS if expressions is None else expressions)
    def get_detection_data(self):
        if 'detect_expression' not in self.on:
            return {}
        now = time.time() - (5 if self.stale else 0)
        expressions, self.flicker = ([self.flicker] if self.flicker else self.expressions), None
        if expressions is None:
            return {'detect_expression': {'found': False, 'faces': [], 'expressions': [], 'time': now}}
        watched = [e for e in expressions if e in self.detectors['detect_expression'].watch_expressions]
        face = {'expressions': watched, 'blendshapes': {'mouthSmileLeft': 0.8 if 'smile' in watched else 0.1}}
        return {'detect_expression': {'found': True, 'faces': [face], 'expressions': watched, 'time': now}}


class FaceRobot(DrivingRobot):
    BEHAVIOURS = {**BEHAVIOURS, 'blind': Blind}
    def __init__(self):
        super().__init__(4, 4)
        self.CAMERA = FaceCamera()
        self.faces = []
    def show_emotion(self, emotion='happy', seconds=None):
        self.faces.append(emotion)


class MirrorExpression(unittest.TestCase):
    def play(self, settings=None, goal=False):
        self.robot = robot = FaceRobot()
        self.addCleanup(robot.stop_task)
        chosen = [('mirror_expression', settings or {})] + ([('blind', {'speed': 0.1})] if goal else [])
        robot.play_behaviours(chosen)
        time.sleep(0.2)

    def make(self, *expressions, seconds=0.5):
        self.robot.CAMERA.expressions = list(expressions)
        time.sleep(seconds)

    def test_smiles_back_within_half_a_second(self):
        self.play()
        self.robot.CAMERA.expressions = ['smile']
        start = time.monotonic()
        while not self.robot.faces and time.monotonic() - start < 1:
            time.sleep(0.01)
        self.assertLess(time.monotonic() - start, 0.5)
        self.assertEqual(self.robot.faces, ['happy'])

    def test_each_expression(self):
        for expressions, face in ((['left_wink'], 'wink'), (['right_wink'], 'wink'), (['pucker'], 'cute'),
                                  (['smile', 'left_wink'], 'wink')): # a wink counts before a smile
            with self.subTest(expressions=expressions):
                self.play()
                self.make(*expressions)
                self.assertEqual(self.robot.faces, [face])
                self.robot.stop_task()

    def test_eyes_closed_only_after_3_seconds(self):
        self.play()
        self.make('eyes_closed', seconds=2.5)
        self.assertEqual(self.robot.faces, []) # just a long blink so far
        self.make('eyes_closed', seconds=0.8)
        self.assertEqual(self.robot.faces, ['sad'])
        self.make(seconds=0.3) # eyes opened: the time starts again
        self.make('eyes_closed', seconds=2.5)
        self.assertEqual(self.robot.faces, ['sad'])

    def test_holding_a_smile_shows_it_once(self):
        self.play()
        self.make('smile', seconds=3)
        self.assertEqual(self.robot.faces, ['happy'])

    def test_at_most_one_change_every_2_seconds(self):
        self.play()
        self.make('smile')
        self.make('pucker', seconds=1)
        self.assertEqual(self.robot.faces, ['happy']) # too soon
        self.make('pucker', seconds=0.8)
        self.assertEqual(self.robot.faces, ['happy', 'cute'])

    def test_smiling_again_after_stopping(self):
        self.play()
        self.make('smile')
        self.make(seconds=1)
        self.make('smile', seconds=1)
        self.assertEqual(self.robot.faces, ['happy', 'happy'])

    def test_one_odd_result_changes_nothing(self):
        self.play()
        self.make()
        for _ in range(5):
            self.robot.CAMERA.flicker = 'smile'
            time.sleep(0.25)
        self.assertEqual(self.robot.faces, [])

    def test_nobody_or_old_results_do_nothing(self):
        self.play()
        self.make(seconds=0.4)
        self.robot.CAMERA.expressions = None
        time.sleep(0.4)
        self.robot.CAMERA.expressions, self.robot.CAMERA.stale = ['smile'], True
        time.sleep(0.6)
        self.assertEqual(self.robot.faces, [])

    def test_runs_alongside_a_goal(self):
        self.play(goal=True)
        self.make('smile')
        self.assertEqual(self.robot.faces, ['happy'])
        self.assertEqual(self.robot.run_state()['in_control'], 'blind')
        self.assertTrue(self.robot.moving)

    def test_turns_the_detector_on_and_watches_the_expressions_it_needs(self):
        robot = FaceRobot()
        robot.CAMERA.set_expressions(['mouth_open'])
        self.robot = robot
        self.addCleanup(robot.stop_task)
        robot.play_behaviours(['mirror_expression'])
        time.sleep(0.2)
        self.assertIn('detect_expression', robot.CAMERA.on)
        self.assertEqual(robot.CAMERA.detectors['detect_expression'].watch_expressions,
                         ['mouth_open', 'left_wink', 'right_wink', 'pucker', 'smile', 'eyes_closed'])

    def test_logs_scores_for_tuning(self):
        with self.assertLogs('Robot.MirrorExpression', logging.INFO) as logs:
            self.play({'log_scores': True})
            self.make('smile', seconds=1.2)
        self.assertTrue(any('mouthSmileLeft 0.80' in line and "['smile']" in line for line in logs.output))


if __name__ == '__main__':
    unittest.main()
