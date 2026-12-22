# Tests finding routines and behaviours in their folders, reading their settings, and the Robot Tester's routes.
# Nothing is sent to the robot. Run from the project folder:   python3 -m unittest discover tests
import json, os, sys, tempfile, time, unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flask import Flask
from robot import Robot # first: it makes the interfaces folder importable
import robot_behaviours, robot_routines
from interfaces.codefinder import convert_settings, describe_settings
from routes import dashboard, tester
from test_run_control import FakeRobot

class TesterRobot(FakeRobot):
    reload_files = Robot.reload_files
    SOUND = None

class Folders(unittest.TestCase):
    """Puts extra files in the package's search path, so the real folders are never written to."""
    def use(self, module, files):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        for name, text in files.items():
            with open(os.path.join(folder.name, name), 'w') as f:
                f.write(text)
        path = list(module.__path__)
        patch = mock.patch.object(module, '__path__', [folder.name] + path)
        patch.start()
        load = module.load_routines if module is robot_routines else module.load_behaviours
        self.addCleanup(load) # runs after patch.stop (clean-ups run in reverse order)
        self.addCleanup(patch.stop)
        load()
        return folder.name, load

    def test_real_folders(self):
        self.assertEqual((robot_routines.ERRORS, robot_behaviours.ERRORS), ([], []))
        self.assertEqual(robot_routines.Routines.ROUTINES,
                         ['face_tracking', 'follow_colour', 'follow_line_camera', 'follow_line_sensors', 'follow_nearest', 'guard', 'hand_control', 'move_direction_until_detection', 'move_toward_colour_detected', 'pick_up_colour', 'place_near_person', 'pose_control', 'wander'])
        self.assertEqual(sorted(robot_behaviours.BEHAVIOURS), ['automated_search', 'avoid_obstacles', 'deliver_colour', 'explore', 'fall_alert', 'mirror_expression', 'stay_within_quadrant', 'stop_on_palm'])
        self.assertEqual(sorted(robot_behaviours.GOAL_BEHAVIOURS), ['automated_search', 'deliver_colour', 'explore'])

    def test_routine_files(self):
        folder, load = self.use(robot_routines, {
            'good.py': 'from .routine_tools import clamp\ndef good(self, speed=0.1):\n    """Goes."""\n    return 1\n',
            'typo.py': 'def typo(self):\n    x = = 1\n',
            'fails.py': 'import time\n\nprint(nothing)\n',
            'quits.py': 'raise SystemExit\n',
            'other_name.py': 'def another(self): pass\n',
            'no_self.py': 'def no_self(): pass\n',
            'stop.py': 'def stop(self): pass\n',
            'two words.py': ''})
        self.assertEqual(robot_routines.Routines.ROUTINES, ['good'])
        errors = {error['file']: error for error in robot_routines.ERRORS}
        self.assertEqual(sorted(errors), ['fails.py', 'no_self.py', 'other_name.py', 'quits.py', 'stop.py', 'two words.py', 'typo.py'])
        self.assertEqual((errors['typo.py']['line'], errors['fails.py']['line']), (2, 3))
        self.assertIn("name 'nothing' is not defined", errors['fails.py']['message'])

        # Fix one, change one and delete one, then reload
        with open(os.path.join(folder, 'typo.py'), 'w') as f:
            f.write('def typo(self): return "fixed"\n')
        with open(os.path.join(folder, 'other_name.py'), 'w') as f:
            f.write('def other_name(self): return 2\n')
        os.remove(os.path.join(folder, 'good.py'))
        load()
        self.assertEqual(robot_routines.Routines.ROUTINES, ['other_name', 'typo'])
        self.assertEqual(robot_routines.Routines().typo(), 'fixed')
        self.assertFalse(hasattr(robot_routines.Routines, 'good'))

    def test_behaviour_files(self):
        self.use(robot_behaviours, {
            'goal.py': 'from .base import Behaviour\nclass Goal(Behaviour):\n    name = "goal"\n    def act(self): pass\n',
            'watch.py': 'from .base import Behaviour\nclass Watch(Behaviour):\n    name = "watch"\n    def wants_control(self): return False\n    def act(self): pass\n',
            'empty.py': 'x = 1\n',
            'no_method.py': 'from .base import Behaviour\nclass N(Behaviour):\n    name = "n"\n'})
        self.assertEqual(sorted(robot_behaviours.BEHAVIOURS), ['goal', 'watch'])
        self.assertEqual(list(robot_behaviours.GOAL_BEHAVIOURS), ['goal'])
        self.assertEqual([error['file'] for error in robot_behaviours.ERRORS], ['empty.py', 'no_method.py'])

    def test_settings(self):
        Routines = robot_routines.Routines
        settings = {s['name']: s for s in describe_settings(Routines.move_direction_until_detection)}
        self.assertEqual({name: s['kind'] for name, s in settings.items()},
                         {'movetype': 'text', 'distanceto': 'number', 'detection_types': 'list', 'detection_colours': 'list',
                          'timelimit': 'number', 'confirmlevel': 'number', 'target_class': 'text'})
        self.assertEqual(len(settings['movetype']['choices']), 7)
        self.assertEqual(settings['target_class']['choices'], []) # only examples
        mode = describe_settings(Routines.move_toward_colour_detected)[2]
        self.assertEqual(mode['choices'], ['turning', 'drifting'])
        self.assertEqual(describe_settings(Routines.face_tracking)[1]['kind'], 'bool')

        self.assertEqual(convert_settings(list(settings.values()),
                                          {'movetype': 'turnleft', 'timelimit': '2.5', 'distanceto': '30', 'confirmlevel': ' ',
                                           'detection_types': 'lidar, line', 'detection_colours': ''}),
                         {'movetype': 'turnleft', 'timelimit': 2.5, 'distanceto': 30, 'detection_types': ['lidar', 'line']})
        for wrong in ({'timelimit': 'abc'}, {'timelimit': 'nan'}, {'timelimit': 'inf'}, {'nothing': '1'}):
            with self.assertRaises(ValueError):
                convert_settings(list(settings.values()), wrong)

    def test_routes(self):
        app = Flask(__name__)
        app.register_blueprint(tester.bp)
        app.register_blueprint(dashboard.bp)
        client, robot = app.test_client(), TesterRobot()
        self.addCleanup(robot.stop_task)
        robot.override_voice = lambda: None
        robot.ROUTINES = robot_routines.Routines.ROUTINES
        play = lambda name, **settings: client.post('/tester/play', data={'name': name, 'settings': json.dumps(settings)})
        with mock.patch.object(tester, 'get_robot', lambda: robot), mock.patch.object(dashboard, 'get_robot', lambda: robot):
            listed = client.get('/tester/list').json
            self.assertEqual([r['name'] for r in listed['routines']], robot.ROUTINES)
            self.assertEqual(listed['errors'], [])
            self.assertEqual(play('shutdown').status_code, 400) # only routines can be played
            self.assertEqual(play('face_tracking', timelimit='soon').json['message'], 'timelimit has to be a number')

            reply = play('face_tracking', timelimit='5', recentre=False).json
            self.assertEqual((reply['message'], reply['running']), ('playing', 'face_tracking'))
            self.assertIn('already running', play('face_tracking').json['message'])
            self.assertIn('Stop the robot', client.post('/tester/reload').json['message'])
            self.assertEqual(client.post('/pause').json['pause_reason'], 'button')
            self.assertIsNone(client.post('/resume').json['pause_reason'])
            self.assertEqual(client.post('/stop').json['last'], {'name': 'face_tracking', 'result': 'was stopped'})
            time.sleep(0.2)
            self.assertEqual(client.post('/tester/reload').json['message'], 'reloaded')

            # Behaviours
            self.assertEqual([(b['name'], b['goal']) for b in listed['behaviours']],
                             [('stop_on_palm', False), ('fall_alert', False), ('stay_within_quadrant', False), ('avoid_obstacles', False), ('mirror_expression', False), ('automated_search', True), ('explore', True), ('deliver_colour', True)])
            play = lambda *chosen: client.post('/tester/play', data={'mode': 'behaviours', 'behaviours': json.dumps(chosen)})
            for wrong in ((), ({'name': 'no'},), ('x',), ({'name': 'explore', 'settings': {'distance': 'far'}},),
                          ({'name': 'stay_within_quadrant', 'settings': {'degrees': '0'}},)):
                self.assertEqual(play(*wrong).status_code, 400)
            robot.LINE_FOLLOWER = mock.Mock(**{'read.return_value': [False] * 4})
            reply = play({'name': 'stay_within_quadrant', 'settings': {'degrees': '90'}},
                         {'name': 'automated_search', 'settings': {'timelimit': '5'}}).json
            self.assertEqual((reply['message'], reply['behaviours']), ('playing', ['stay_within_quadrant', 'automated_search']))
            time.sleep(0.2)
            self.assertEqual(robot.run_state()['in_control'], 'automated_search')
            client.post('/stop')
        with mock.patch.object(tester, 'get_robot', lambda: None):
            self.assertEqual(play('face_tracking').json, {'message': 'robot not loaded'})


if __name__ == '__main__':
    unittest.main()
