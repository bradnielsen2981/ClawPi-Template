# Tests how the behaviour manager shares the robot between behaviours, with a pretend robot: nothing moves.
# Run from the project folder:   python3 -m unittest discover tests
import os, sys, threading, time, unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_run_control import FakeRobot
from robot_behaviours import Behaviour


class Goal(Behaviour):
    """Drives for timelimit seconds."""
    name = 'goal'
    def setup(self, timelimit=10):
        self.timelimit, self.starts = timelimit, 0
    def act(self):
        self.starts += 1
        while self.keep_going():
            self.robot.drive(timelimit=0.3)

class Watcher(Behaviour):
    """Takes over for 0.2 s when told to."""
    name = 'watcher'
    def setup(self, seconds=0.2):
        self.seconds, self.wanted, self.acts = seconds, False, 0
    def wants_control(self):
        return "told to" if self.wanted else False
    def act(self):
        self.wanted = False
        self.acts += 1
        self.robot.move_backward(self.seconds)

class Second(Watcher):
    name = 'second'

class Stubborn(Goal):
    """Never notices that it has been cancelled."""
    name = 'stubborn'
    def act(self):
        self.starts += 1
        time.sleep(1.2)

class Beeper(Watcher):
    name = 'beeper'
    uses_wheels = False
    then = None
    def act(self):
        self.wanted = False
        self.acts += 1
        if self.then:
            self.then()
        time.sleep(0.2)

class Broken(Watcher):
    name = 'broken'
    def act(self):
        raise ValueError('oops')


class Behaviours(unittest.TestCase):
    def setUp(self):
        self.robot = robot = FakeRobot()
        robot.BEHAVIOURS = {cls.name: cls for cls in (Goal, Watcher, Second, Stubborn, Beeper, Broken)}
        robot.GOAL_BEHAVIOURS = {'goal': Goal, 'stubborn': Stubborn}
        self.addCleanup(robot.stop_task)

    def play(self, *chosen):
        worker = self.robot.play_behaviours(chosen)
        time.sleep(0.15)
        return worker, *[entry.behaviour for entry in self.robot._manager.entries]

    @property
    def in_control(self):
        return self.robot.run_state()['in_control']

    def test_more_important_one_interrupts_then_goal_starts_again(self):
        _, watcher, goal = self.play(('watcher', {'seconds': 0.5}), 'goal')
        self.assertEqual((self.in_control, self.robot.task, self.robot.routine), ('goal', 'goal', 'drive'))
        watcher.wanted = True
        time.sleep(0.15)
        state = self.robot.run_state()
        self.assertEqual((state['in_control'], state['reason'], self.robot.routine), ('watcher', 'told to', 'Ready'))
        began = self.robot._manager.in_control.thread.name
        since = time.monotonic()
        time.sleep(0.2) # a few wheel commands
        self.assertFalse(self.robot.moved_since(since, 'behaviour goal')) # only the watcher drives
        self.assertTrue(self.robot.moved_since(since, began))
        time.sleep(0.4)
        self.assertEqual((self.in_control, goal.starts, watcher.acts), ('goal', 2, 1))
        self.assertTrue(self.robot.moving)
        self.assertEqual(self.robot.CAMERA.on, ['detect_line']) # detectors were put back in between

    def test_order_decides(self):
        _, watcher, second = self.play('watcher', 'second')
        self.assertIsNone(self.in_control)
        watcher.wanted = second.wanted = True
        time.sleep(0.1)
        self.assertEqual(self.in_control, 'watcher')
        time.sleep(0.25)
        self.assertEqual(self.in_control, 'second') # its turn next
        self.robot.stop_task()
        _, second, watcher = self.play('second', 'watcher') # the other way round
        watcher.wanted = second.wanted = True
        time.sleep(0.1)
        self.assertEqual(self.in_control, 'second')

    def test_less_important_one_waits(self):
        _, goal, watcher = self.play('goal', 'watcher')
        watcher.wanted = True
        time.sleep(0.2)
        self.assertEqual((self.in_control, watcher.acts, goal.starts), ('goal', 0, 1))

    def test_finishes_when_the_goal_does(self):
        worker, watcher, goal = self.play('watcher', ('goal', {'timelimit': 0.5}))
        watcher.wanted = True # an interruption doesn't start the time limit again
        worker.join(1.5)
        self.assertFalse(worker.is_alive() or self.robot.is_busy or self.robot.moving)
        self.assertEqual(self.robot.run_state()['last'], {'name': 'behaviours', 'result': 'finished'})

    def test_stop(self):
        worker, watcher, _ = self.play('watcher', 'goal')
        watcher.seconds = 5
        watcher.wanted = True
        time.sleep(0.1)
        self.robot.stop_task()
        stopped = time.monotonic()
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.moved_since(stopped))
        self.assertEqual((self.robot.task, self.robot.behaviours, self.robot.CAMERA.on), (None, [], []))

    def test_pause_drive_by_hand_and_resume(self):
        _, watcher, goal = self.play('watcher', 'goal')
        watcher.seconds = 0.3
        watcher.wanted = True
        time.sleep(0.1)
        self.robot.hold_action('forward') # part way through the watcher's move
        paused = time.monotonic()
        self.robot._hold_step('forward', 0.05)
        self.assertTrue(self.robot.moving)
        time.sleep(0.5)
        self.assertFalse(self.robot.moved_since(paused, 'behaviour watcher') or self.robot.moved_since(paused, 'behaviour goal'))
        self.robot.release_hold()
        self.assertEqual(self.in_control, 'watcher')
        self.assertTrue(self.robot.resume())
        time.sleep(0.1)
        self.assertEqual(self.in_control, 'watcher') # finishing its move
        time.sleep(0.35)
        self.assertEqual((self.in_control, watcher.acts), ('goal', 1))

    def test_stubborn_act_cannot_block_a_safety_behaviour(self):
        _, watcher, stubborn = self.play(('watcher', {'seconds': 0.1}), 'stubborn')
        began = time.monotonic()
        watcher.wanted = True
        while self.in_control != 'watcher' and time.monotonic() < began + 2:
            time.sleep(0.005)
        self.assertLess(time.monotonic() - began, 0.75)
        time.sleep(0.2)
        self.assertEqual((self.in_control, stubborn.starts), (None, 1)) # not started twice at once
        time.sleep(0.5)
        self.assertEqual((self.in_control, stubborn.starts), ('stubborn', 2))

    def test_behaviour_without_wheels_runs_alongside(self):
        _, goal, beeper = self.play('goal', 'beeper')
        beeper.wanted = True
        time.sleep(0.1)
        self.assertEqual((beeper.acts, goal.starts, self.in_control, self.robot.task), (1, 1, 'goal', 'goal'))
        time.sleep(0.2)
        self.assertTrue(self.robot.moving)

    def test_behaviour_without_wheels_can_stop_everything(self):
        worker, _, beeper = self.play('goal', 'beeper')
        beeper.then = self.robot.stop_task
        beeper.wanted = True
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.is_busy or self.robot.moving)

    def test_behaviour_without_wheels_cannot_drive(self):
        worker, _, beeper = self.play('goal', 'beeper')
        beeper.then = lambda: self.robot.set_velocity(0.1)
        beeper.wanted = True
        worker.join(1)
        self.assertIn('uses_wheels = False', self.robot.run_state()['last']['result'])
        self.assertFalse(self.robot.moving)

    def test_crash_stops_everything(self):
        worker, broken, _ = self.play('broken', 'goal')
        broken.wanted = True
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.is_busy or self.robot.moving)
        self.assertIn('ValueError: oops', self.robot.run_state()['last']['result'])

    def test_spoken_move_interrupts_the_goal_only(self):
        _, watcher, goal = self.play('watcher', 'goal')
        done = []
        speak = lambda: done.append(self.robot.do_spoken('spoken_move', lambda: self.robot.move_forward(0.3)))
        voice = threading.Thread(target=speak)
        voice.start()
        time.sleep(0.15)
        self.assertEqual(self.in_control, 'spoken_move')
        voice.join(1)
        time.sleep(0.1)
        self.assertEqual((done, self.in_control, goal.starts), ([True], 'goal', 2))
        # A safety behaviour interrupts it, and then it is dropped
        voice = threading.Thread(target=speak)
        voice.start()
        time.sleep(0.15)
        watcher.wanted = True
        voice.join(1)
        time.sleep(0.35)
        self.assertEqual((done, watcher.acts, self.in_control), ([True, False], 1, 'goal'))

    def test_spoken_move_while_paused_ends_by_itself(self):
        self.play('goal')
        self.robot.pause()
        voice = threading.Thread(target=self.robot.do_spoken, daemon=True,
                                 args=('spoken_move', lambda: self.robot.move_forward(0.2)))
        voice.start()
        time.sleep(0.1)
        self.assertTrue(self.robot.moving)
        voice.join(0.5)
        self.assertFalse(voice.is_alive() or self.robot.moving)
        self.assertTrue(self.robot.paused)

    def test_person_driving_drops_a_spoken_move(self):
        self.play('watcher', 'goal')
        done = []
        voice = threading.Thread(target=lambda: done.append(
            self.robot.do_spoken('spoken_move', lambda: self.robot.move_forward(5))))
        voice.start()
        time.sleep(0.1)
        self.robot.hold_action('forward')
        voice.join(1)
        self.assertEqual(done, [False])
        self.robot.release_hold()
        self.robot.resume()
        time.sleep(0.2)
        self.assertEqual(self.in_control, 'goal')

    def test_routine_and_goal_started_by_voice_join_in(self):
        worker, watcher, goal = self.play('watcher', 'goal')
        ended = threading.Event()
        guest = self.robot.start_routine('drive', when_done=ended.set, timelimit=0.2)
        time.sleep(0.1)
        self.assertEqual((self.in_control, self.robot.behaviours), ('drive', ['watcher', 'goal']))
        self.assertTrue(ended.wait(1))
        self.assertFalse(guest.is_alive())
        guest = self.robot.start_task('goal', timelimit=0.4)
        time.sleep(0.1)
        watcher.wanted = True # a goal carries on after being interrupted, with the same time limit
        guest.join(2)
        self.assertFalse(guest.is_alive())
        time.sleep(0.1)
        self.assertTrue(worker.is_alive() and self.in_control == 'goal')

    def test_commands_from_outside_are_ignored(self):
        self.play('goal')
        since = time.monotonic()
        self.robot.set_velocity(0.1) # e.g. from a Flask route
        self.assertFalse(self.robot.moved_since(since, threading.current_thread().name))

    def test_wrong_choices(self):
        for wrong in ([], ['nothing'], ['goal', 'goal']):
            with self.assertRaises(ValueError):
                self.robot.play_behaviours(wrong)
        with self.assertRaises(TypeError):
            self.robot.play_behaviours([('goal', {'wrong': 1})])
        self.assertFalse(self.robot.is_busy)

    def test_stay_within_quadrant_with_explore(self):
        robot = self.robot = FakeRobot()
        self.addCleanup(robot.stop_task)
        robot.DRIVE_SPEED = robot.TURN_SPEED = 0.1
        robot.LINE_FOLLOWER = mock.Mock(**{'read.return_value': [False] * 4})
        robot.get_distance_ahead = lambda: 2.0
        yaw = [0.0]
        def get_yaw(): # turns a little each time it is asked
            yaw[0] -= 0.2
            return yaw[0]
        robot.get_yaw = get_yaw
        _, stay, _ = self.play(('stay_within_quadrant', {'reverse_distance': 0.03}), 'explore')
        self.assertEqual((self.in_control, robot.routine), ('explore', 'move_direction_until_detection'))
        robot.LINE_FOLLOWER.read.return_value = [True, False, False, False]
        time.sleep(0.15)
        robot.LINE_FOLLOWER.read.return_value = [False] * 4 # it has backed off the line
        self.assertEqual((self.in_control, robot.run_state()['reason']), ('stay_within_quadrant', 'line seen'))
        deadline = time.monotonic() + 4
        while self.in_control != 'explore' and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual((self.in_control, stay.boundaries_hit, robot.is_shutdown), ('explore', 1, False))


if __name__ == '__main__':
    unittest.main()
