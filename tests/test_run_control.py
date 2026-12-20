# Tests Stop, Pause and Resume with a pretend robot: no ROS connection is made and nothing moves.
# Run from the project folder:   python3 -m unittest discover tests
import logging, os, sys, threading, time, unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from interfaces.robotinterface import RobotInterface
from robot_behaviours import Behaviour, BEHAVIOURS, GOAL_BEHAVIOURS
from robot_routines import Routines
from robot_routines.routine_tools import PID, routine_running, using_detectors


class FakePublisher():
    """Records the wheel commands instead of sending them: a list of (time, is it moving?, thread name)."""
    def __init__(self):
        self.sent = []
    def publish(self, msg):
        moving = bool(msg.linear.x or msg.linear.y or msg.angular.z)
        self.sent.append((time.monotonic(), moving, threading.current_thread().name))

class FakeCamera():
    def __init__(self):
        self.on, self.colours, self.output_message = [], ['red'], ''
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
        time.sleep(0.02)
        return {}

class TwoDrives(Behaviour):
    name = 'two_drives'
    def setup(self, timelimit=5): self.timelimit = timelimit
    def act(self):
        while self.keep_going():
            self.robot.drive(timelimit=0.2)

class FakeRobot(RobotInterface, Routines):
    BEHAVIOURS = {**BEHAVIOURS, 'two_drives': TwoDrives}
    GOAL_BEHAVIOURS = {**GOAL_BEHAVIOURS, 'two_drives': TwoDrives}
    TASKS = ['two_routines', 'never_checks', 'timed_move', 'slow_to_stop']
    ROUTINES = Routines.ROUTINES + ['drive']

    def __init__(self):
        self._setup_state()
        self.logger = logging.getLogger('fake robot')
        self.logger.disabled = True
        self.stop_count, self._auto_stop_at, self._drive_lock = 0, None, threading.Lock()
        self.default_speed = self.default_turn_speed = 0.1
        self._last_speed_warning = 0
        self._cmd_vel_pub = FakePublisher()
        self.CAMERA = FakeCamera()
        self.log = []
    def set_led_colour(self, colour=None): pass

    def drive(self, timelimit=5):
        self.set_routine('drive')
        self.log.append('drive')
        try:
            with using_detectors(self, 'detect_line'):
                endtime = self.run_clock() + timelimit
                while routine_running(self, 'drive', endtime):
                    self.set_velocity(0.1)
                    time.sleep(0.02)
        finally:
            self.stop_routine()

    def two_routines(self):
        self.set_task('two_routines')
        try:
            self.drive()
            self.drive()
            self.log.append('finished')
        finally:
            if self.task == 'two_routines':
                self.stop_task()

    def never_checks(self): # a student's loop that forgets to check for Stop
        self.set_task('never_checks')
        while True:
            self.set_velocity(0.1)
            time.sleep(0.02)

    def timed_move(self):
        self.set_task('timed_move')
        self.move_forward(0.5)
        self.log.append('moved')
        self.stop_task()

    def slow_to_stop(self): # ignores Stop for longer than start_routine waits
        self.set_task('slow_to_stop')
        time.sleep(3.6)
        self.stop_task()
        self.stop_routine()
        self.stop()

    # what the wheels did
    def moved_since(self, when, thread=None):
        return any(moving for at, moving, name in self._cmd_vel_pub.sent if at > when and thread in (None, name))
    @property
    def moving(self):
        return bool(self._cmd_vel_pub.sent) and self._cmd_vel_pub.sent[-1][1]


class RunControl(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.addCleanup(self.robot.stop_task)

    def start(self, name):
        worker = self.robot.start_task(name) if name in FakeRobot.TASKS else self.robot.start_routine(name)
        time.sleep(0.15)
        return worker

    def test_stop_ends_the_whole_task(self):
        worker = self.start('two_routines')
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        stopped = time.monotonic()
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertEqual(self.robot.log, ['drive']) # the second routine never started
        self.assertFalse(self.robot.moved_since(stopped))
        self.assertFalse(self.robot.is_busy or self.robot.is_shutdown)
        self.assertEqual(self.robot.CAMERA.on, []) # detectors put back

    def test_stop_ends_a_loop_that_never_checks(self):
        worker = self.start('never_checks')
        self.robot.stop_task()
        stopped = time.monotonic()
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertFalse(self.robot.moved_since(stopped))

    def test_nothing_slips_out_after_stop(self):
        for _ in range(100):
            self.robot.start_task('never_checks')
            time.sleep(0.001)
            self.robot.stop_task()
            stopped = time.monotonic()
            time.sleep(0.003)
            self.assertFalse(self.robot.moved_since(stopped))

    def test_old_run_cannot_disturb_a_new_one(self):
        self.start('slow_to_stop')
        new = self.robot.start_routine('drive') # waits 3 s for the old one, then starts anyway
        time.sleep(1.0) # the old one has now cleaned up
        self.assertTrue(new.is_alive())
        self.assertEqual(self.robot.routine, 'drive')
        self.assertTrue(self.robot.moving)
        self.assertEqual(self.robot.CAMERA.on, ['detect_line'])

    def test_stop_while_starting(self):
        self.start('slow_to_stop')
        threading.Timer(0.5, self.robot.stop_task).start()
        self.assertIsNone(self.robot.start_routine('drive'))
        self.assertFalse(self.robot.is_busy)

    def test_pause_and_resume(self):
        worker = self.start('drive')
        self.assertTrue(self.robot.pause())
        paused = time.monotonic()
        time.sleep(0.4)
        self.assertFalse(self.robot.moved_since(paused))
        state = self.robot.run_state()
        self.assertEqual((state['running'], state['pause_reason'], state['last']), ('drive', 'button', None))
        self.assertTrue(self.robot.resume())
        time.sleep(0.15)
        self.assertTrue(self.robot.moving and worker.is_alive())

    def test_paused_time_does_not_count(self):
        worker = self.robot.start_routine('drive', timelimit=0.4)
        time.sleep(0.1)
        self.robot.pause()
        time.sleep(0.6)
        self.robot.resume()
        worker.join(0.15)
        self.assertTrue(worker.is_alive())
        worker.join(0.5)
        self.assertFalse(worker.is_alive())

    def test_pause_in_the_middle_of_a_move(self):
        self.start('timed_move') # 0.15 s of its 0.5 s done
        self.robot.pause()
        time.sleep(0.6)
        self.assertEqual(self.robot.log, [])
        self.robot.resume()
        resumed = time.monotonic()
        while not self.robot.log and time.monotonic() < resumed + 2:
            time.sleep(0.005)
        self.assertAlmostEqual(time.monotonic() - resumed, 0.35, delta=0.12)

    def test_stop_while_paused(self):
        worker = self.start('two_routines')
        self.robot.pause()
        self.robot.stop_task()
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.paused or self.robot.is_busy)
        self.assertFalse(self.robot.resume())

    def test_driving_by_hand_pauses(self):
        for name in ('drive', 'never_checks'):
            with self.subTest(name):
                worker = self.start(name)
                self.robot.hold_action('forward')
                pressed = time.monotonic()
                self.assertEqual(self.robot.pause_reason, 'manual driving')
                self.robot._hold_step('forward', 0.05)
                time.sleep(0.1)
                self.assertTrue(self.robot.moving)
                self.assertFalse(self.robot.moved_since(pressed, name))
                self.assertFalse(self.robot.resume()) # not while the button is held
                self.robot.release_hold()
                released = time.monotonic()
                time.sleep(0.2)
                self.assertFalse(self.robot.moved_since(released)) # letting go doesn't resume
                self.assertTrue(self.robot.resume())
                time.sleep(0.15)
                self.assertTrue(self.robot.moving and worker.is_alive())
                self.robot.stop_task()

    def test_driving_by_hand_with_nothing_running(self):
        self.assertTrue(self.robot.hold_action('forward'))
        self.assertFalse(self.robot.paused)
        self.robot.release_hold()
        self.robot._hold_step('forward', 0.05) # a step that was already on its way
        self.assertFalse(self.robot.moving)

    def test_existing_routines(self):
        robot = self.robot
        robot.DRIVE_SPEED, robot.TURN_SPEED = 0.1, 0.1
        for name, settings in (('move_direction_until_detection', {}), ('move_toward_colour_detected', {'colour': 'blue'}),
                               ('face_tracking', {'recentre': False})):
            with self.subTest(name):
                robot.start_routine(name, timelimit=0.3, **settings).join(2) # runs out of time
                self.assertFalse(robot.is_shutdown or robot.is_busy, robot.shutdown_reason)
                worker = robot.start_routine(name, timelimit=30, **settings)
                time.sleep(0.1)
                self.assertEqual(robot.routine, name)
                robot.stop_task()
                worker.join(1)
                self.assertFalse(worker.is_alive() or robot.is_shutdown)
                self.assertEqual((robot.CAMERA.on, robot.CAMERA.colours), ([], ['red']))

    def test_goal_behaviour(self):
        robot = self.robot
        robot.start_task('two_drives', timelimit=0.5).join(2)
        self.assertEqual(len(robot.log), 3) # at 0, 0.2 and 0.4 s, then out of time
        self.assertFalse(robot.is_busy or robot.is_shutdown)
        worker = robot.start_task('two_drives')
        time.sleep(0.1)
        self.assertEqual((robot.task, robot.routine), ('two_drives', 'drive'))
        robot.stop_task()
        stopped = time.monotonic()
        worker.join(1)
        self.assertFalse(worker.is_alive() or robot.is_busy or robot.moved_since(stopped))

    def test_automated_search(self):
        robot = self.robot
        with self.assertRaises(TypeError):
            robot.start_task('automated_search', wrong=1)
        with self.assertRaises(ValueError):
            robot.start_task('stay_within_quadrant') # not a goal
        worker = robot.start_task('automated_search', timelimit=0.3)
        self.assertTrue(robot.pause())
        time.sleep(0.5)
        self.assertTrue(worker.is_alive()) # paused time doesn't count
        robot.resume()
        worker.join(1)
        self.assertFalse(worker.is_alive() or robot.is_shutdown)

    def test_run_state_says_how_it_ended(self):
        robot = self.robot
        self.assertEqual(robot.run_state(), {'running': None, 'pause_reason': None, 'last': None, 'behaviours': [],
                                             'in_control': None, 'reason': ''})
        robot.start_routine('drive', timelimit=0.1).join(1)
        self.assertEqual(robot.run_state()['last'], {'name': 'drive', 'result': 'finished'})
        self.start('drive')
        robot.stop_task()
        self.assertEqual(robot.run_state()['last'], {'name': 'drive', 'result': 'was stopped'})

    def test_routine_that_crashes_without_cleaning_up(self):
        robot = self.robot
        def broken(timelimit=1):
            robot.set_routine('broken')
            robot.set_velocity(0.1)
            raise KeyError('oops')
        robot.ROUTINES, robot.broken = ['broken'], broken
        robot.start_routine('broken').join(1)
        self.assertFalse(robot.is_busy or robot.moving)
        self.assertIn("KeyError: 'oops'", robot.run_state()['last']['result'])

    def test_pid(self):
        self.assertEqual(PID(kp=2).update(3, now=0), 6)
        self.assertEqual(PID(kp=2, limit=1).update(-3, now=0), -1)
        integral = PID(kp=0, ki=1)
        integral.update(1, now=0)
        self.assertEqual(integral.update(1, now=2), 2)


if __name__ == '__main__':
    unittest.main()
