# -*- coding: utf-8 -*-
# container for more advanced functionality
# use Ctrl + K, Ctrl + 0 to minimise all coding blocks in VSCODE
#
# RobotInterface IS a ClawPi (it inherits the ROS movement, servo, LED and sensor functions) and HAS the other
# interfaces (CAMERA, LIDAR, LINE_FOLLOWER, SOUND, MAPPING). It also keeps track of what the robot is doing:
#
#   self.task      the behaviour in control, e.g. 'automated_search' (they are in robot_behaviours/), or None
#   self.routine   the routine running right now, e.g. 'face_tracking' (routines are in robot_routines/),
#                  "Ready" when none is, or a behaviour's name while that behaviour has interrupted it
#
# Each task or routine started with start_task / start_routine is a Run (see below) on its own thread. Stop cancels
# the Run, so nothing it does afterwards can move the wheels. pause() and resume() hold it and let it carry on.
#
# Several threads use these (Flask, the voice agent, behaviours, tasks), so READ them freely but only CHANGE them
# with the methods below (set_task, set_routine, stop_task, stop_routine...), which use self.state_lock.
import time, sys, os, math, logging, threading

sys.path.append(os.path.abspath(os.path.dirname(__file__)))
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) # the project folder, for robot_behaviours/ and behaviourmanager.py

from clawpiinterface import (ClawPi, SERVO_LIMITS, CAMERA_PAN_SERVO_ID, CAMERA_TILT_SERVO_ID, CAMERA_PAN_TRIM,
                             CAMERA_TILT_TRIM, CAMERA_ANGLE_LIMIT, CAMERA_TILT_DOWN_LIMIT, CLAW_GRIP_SERVO_ID, CLAW_LIFT_SERVO_ID, CLAW_OPEN, CLAW_CLOSED,
                             CLAW_LIFT_UP, CLAW_LIFT_DOWN)
from movementlimits import MAX_LINEAR_SPEED, MAX_ANGULAR_SPEED
from camerainterface import CameraInterface
from lidarinterface import LidarInterface
from linefollowerinterface import LineFollowerInterface
from mappinginterface import MappingInterface
from loggerinterface import get_logger
from codefinder import describe_crash
from robot_behaviours import BEHAVIOURS, GOAL_BEHAVIOURS
from runs import Run, RunCancelled
from behaviourmanager import BehaviourManager, Entry, Guest

# RGB values used to show a detection colour on the robot's LEDs
LED_COLOURS = {
    'red': (255, 0, 0), 'green': (0, 255, 0), 'dark_green': (0, 100, 0), 'blue': (0, 0, 255),
    'yellow': (255, 255, 0), 'white': (255, 255, 255), 'black': (0, 0, 0),
}

# Starting speeds for the dashboard buttons and the routines, used until the saved ones are applied (Movement Settings
# on the config page, see apply_config). Use self.DRIVE_SPEED and self.TURN_SPEED in code, not these.
DRIVE_SPEED = 0.15 # m/s
TURN_SPEED = 0.5   # rad/s

# DASHBOARD HOLD CONTROLS -----------------------------------------------------------
# A dashboard button keeps its action going while it is held: the browser re-sends the action every 0.5 s.
# If nothing is heard for HOLD_TIMEOUT seconds (lost wifi, crashed tab, missed mouse release) the robot stops.
HOLD_TIMEOUT = 1.5  # seconds
HOLD_RATE_HZ = 20   # how often a held action is updated
ORBIT_RADIUS = 0.3  # metres, distance to the point the robot orbits around (in front of it)
DIAGONAL = math.sqrt(0.5)

# Held movements: (forward, left, anticlockwise), as fractions of DRIVE_SPEED, DRIVE_SPEED and TURN_SPEED
# (see RobotInterface.hold_velocity)
HOLD_DRIVES = {
    'forward': (1, 0, 0),         'reverse': (-1, 0, 0),
    'slide_left': (0, 1, 0),      'slide_right': (0, -1, 0),
    'diagonal_left': (DIAGONAL, DIAGONAL, 0), 'diagonal_right': (DIAGONAL, -DIAGONAL, 0),
    'turn_left': (0, 0, 1),       'turn_right': (0, 0, -1),
    # Orbit: slide sideways while turning, so the robot keeps facing a point ORBIT_RADIUS in front of it
    # (the turn comes from the sliding speed instead of TURN_SPEED)
    'orbit_left': (0, 1, None),   'orbit_right': (0, -1, None),
    # Drive: forward while turning (a curve)
    'drive_left': (1, 0, 1),      'drive_right': (1, 0, -1),
}

# Held camera moves: (pan direction, tilt direction). Positive pan = left, positive tilt = up.
CAMERA_SPEED = 60   # degrees per second while held
CAMERA_LIMIT = CAMERA_ANGLE_LIMIT   # never more than 60 degrees left/right/up/down
HOLD_CAMERA = {'camera_left': (1, 0), 'camera_right': (-1, 0), 'camera_up': (0, 1), 'camera_down': (0, -1)}

def _camera_range(servo_id, trim, lowest=-CAMERA_LIMIT):
    """The camera angles (degrees) a gimbal servo can really reach, between lowest and CAMERA_LIMIT."""
    low, high = SERVO_LIMITS[servo_id]
    to_angle = lambda pulse: (pulse - 1500) / 1000 * 90 - trim
    return max(lowest, to_angle(low)), min(CAMERA_LIMIT, to_angle(high))
PAN_RANGE = _camera_range(CAMERA_PAN_SERVO_ID, CAMERA_PAN_TRIM)
TILT_RANGE = _camera_range(CAMERA_TILT_SERVO_ID, CAMERA_TILT_TRIM, CAMERA_TILT_DOWN_LIMIT)

# Held claw moves: (servo, direction, lowest pulse, highest pulse)
CLAW_SPEED = 500    # microseconds of servo pulse per second while held (about 1.3 s from closed to open)
HOLD_CLAW = {
    'claw_open':  (CLAW_GRIP_SERVO_ID, 1, CLAW_CLOSED, CLAW_OPEN),
    'claw_close': (CLAW_GRIP_SERVO_ID, -1, CLAW_CLOSED, CLAW_OPEN),
    'claw_raise': (CLAW_LIFT_SERVO_ID, 1, CLAW_LIFT_DOWN, CLAW_LIFT_UP),
    'claw_lower': (CLAW_LIFT_SERVO_ID, -1, CLAW_LIFT_DOWN, CLAW_LIFT_UP),
}
HOLD_ACTIONS = set(HOLD_DRIVES) | set(HOLD_CAMERA) | set(HOLD_CLAW)

class SilentSound():
    """
    Stands in for the voice agent if it can't be loaded. It has the same basic methods, so calls like
    ROBOT.SOUND.say("Hello") keep working; say() prints the message instead of speaking it.
    """
    speaker_on = False
    def say(self, message, block=False, voice=None, force=False):
        print(f"[sound off] {message}")
    def set_speaker(self, on): pass
    def load_mp3(self, song): pass
    def play_music(self, times=-1): pass
    def pause_music(self): pass
    def unpause_music(self): pass
    def stop_music(self): pass
    def set_volume(self, v=0.8): pass
    def get_volume(self): return None
    def stop_speaking(self): pass
    def start_listening(self, *args, **kwargs): print("[sound off] can't listen, the voice agent didn't start")
    def stop_listening(self): pass
    def start_wake_word_watch(self): pass
    def stop_wake_word_watch(self): pass
    def stop(self): pass

class RobotInterface(ClawPi):
    DRIVE_SPEED = DRIVE_SPEED
    TURN_SPEED = TURN_SPEED
    # What start_task / start_routine (and the voice agent) can start: the goal behaviours in robot_behaviours/, any
    # methods of Robot listed in TASKS, and the files in robot_routines/.
    BEHAVIOURS = BEHAVIOURS
    GOAL_BEHAVIOURS = GOAL_BEHAVIOURS
    TASKS = []

    def __init__(self):
        """
        Initializes the Robot Interface, sets up sound and camera modules,
        and waits for hardware to warm up.
        """
        self._setup_state()
        self.camera_pan, self.camera_tilt = 0, 0
        self.logger = get_logger('Robot') # logs/robot.log
        # Saved settings (interfaces/configinterface.py). Robot sets self.CONFIG before calling this; without one
        # every interface keeps its built-in defaults.
        self.CONFIG = getattr(self, 'CONFIG', None)
        robot_name = self.CONFIG.get('general.robot_name', 'Wally') if self.CONFIG else 'Wally'

        # Speaker, music and voice commands through the WonderEcho Pro (see voiceagentinterface.py).
        # Listening and the voice both start off: the Voice Agent card's Listen and Voice buttons turn them on
        # (or SOUND.start_listening() and SOUND.set_speaker(True) in code).
        try:
            from voiceagentinterface import VoiceAgentInterface
            self.SOUND = VoiceAgentInterface(robot=self, name=robot_name)
            self.SOUND.set_speaker(False)
        except Exception as e:
            self.logger.error(f"Voice agent failed to start, sound is off: {e}")
            self.SOUND = SilentSound()

        super().__init__() # connects to the robot through ROS 2

        # The claw starts closed (the board's power-on position). Nothing is sent to it, so it doesn't move or strain;
        # it is only recorded as closed, so the dashboard's claw buttons know where it is: Open moves it straight
        # away and Close has nothing to do.
        self.remember_servo_position(CLAW_GRIP_SERVO_ID, CLAW_CLOSED)

        self.CAMERA = CameraInterface(node=self.node) # shares the robot's ROS connection
        self.CAMERA.start()

        # 4 channel line follower under the front of the robot (read over I2C, see linefollowerinterface.py).
        # If it can't be used, LINE_FOLLOWER.available is False and its readings are None.
        self.LINE_FOLLOWER = LineFollowerInterface() # logs/linefollower.log

        # The lidar and mapping interfaces are only created the first time they are used (see LIDAR and MAPPING)
        self._lidar = None
        self._mapping = None
        self._interface_lock = threading.Lock() # Flask threads could otherwise create two at once
        self.starttime = time.time() # when did robot get created

        # Safety loop for the dashboard's hold-down buttons (see hold_action)
        self._hold_thread = threading.Thread(target=self._hold_loop, daemon=True)
        self._hold_thread.start()

        # Let the voice agent start this robot's tasks and routines (see TASKS and ROUTINES)
        if hasattr(self.SOUND, 'add_robot_commands'):
            self.SOUND.add_robot_commands(self)

        # Apply the saved settings, then keep applying them as they change on the config page
        if self.CONFIG is not None:
            self.apply_config(self.CONFIG.get_prefix(''))
            self.CONFIG.on_change(self.apply_config)
        return

    def _setup_state(self):
        """What the robot is doing (see the top of this file). Change these only with the methods below."""
        self.task = None
        self.routine = "Ready"
        self.state_lock = threading.Lock() # protects the task, routine, run, pause and shutdown state
        self.is_shutdown = False           # True once shutdown() has started: nothing new can start after that
        self.shutdown_reason = None        # why emergency_shutdown() shut the robot down

        self._run = None                   # the newest Run
        self._worker = None                # its thread
        self._start_lock = threading.Lock() # one start at a time
        self._stop_presses = 0             # so a Stop pressed while something is starting isn't missed
        self.pause_reason = None           # why the run is paused ('button' or 'manual driving'), None if it isn't
        self._pause_began = 0
        self._held_seconds = 0             # total time paused, left out of run_clock()
        # Checking that a thread may drive and sending its command happen inside this lock, so no command can slip out
        # just after Stop, Pause or a behaviour taking over
        self._wheel_lock = threading.RLock()

        self._hold = (None, 0)  # (held dashboard action, time it must stop by)
        self.override_count = 0 # goes up when a person takes over (see override_voice); the voice agent drops older work
        self._hold_lock = threading.Lock()
        self._hold_quit = threading.Event()

    #---SAVED SETTINGS (the config table)--------------------------------------------------
    def apply_config(self, changes):
        """
        Applies settings from the config table to the camera, detectors and voice agent. Called with every setting
        when the robot starts, then with each change made on the config page (CONFIG.on_change).

        Args:
            changes (dict): key -> value, e.g. {'camera.gamma': 200, 'detect_face.confidence_level': 0.6}.
        """
        if self.is_shutdown:
            return
        config = self.CONFIG
        if any(key.startswith('camera.') for key in changes):
            # All four together, so exposure is only sent when auto exposure is off
            camera = config.get_prefix('camera.')
            self.CAMERA.set_camera_settings(**{key[len('camera.'):]: value for key, value in camera.items()})
        detector_settings = {k: v for k, v in changes.items() if k.startswith('detect')}
        if detector_settings:
            self.CAMERA.apply_detector_settings(detector_settings)
        # Movement: the page uses cm and degrees per second. ClawPi also limits every command (movementlimits.py).
        for key, attribute, convert, limit in (
                ('movement.button_drive_speed', 'DRIVE_SPEED', lambda cm: cm / 100, MAX_LINEAR_SPEED),
                ('movement.button_turn_speed', 'TURN_SPEED', math.radians, MAX_ANGULAR_SPEED),
                ('movement.drive_speed', 'default_speed', lambda cm: cm / 100, MAX_LINEAR_SPEED),
                ('movement.turn_speed', 'default_turn_speed', math.radians, MAX_ANGULAR_SPEED)):
            if key in changes:
                setattr(self, attribute, max(0.0, min(limit, convert(changes[key]))))
        sound = self.SOUND
        if 'voice.volume' in changes and hasattr(sound, 'get_volume'):
            if config.is_set('voice.volume'):
                sound.set_volume(changes['voice.volume'])
            else: # first start: remember the speaker's own volume instead of changing it
                volume = sound.get_volume()
                if volume is not None:
                    config.set('voice.volume', volume, notify=False)
        if 'voice.piper_voice' in changes and hasattr(sound, 'set_piper_voice'):
            if not sound.set_piper_voice(changes['voice.piper_voice'], save=False):
                self.logger.warning(f"Piper voice {changes['voice.piper_voice']!r} is not installed")
        if 'voice.min_command_level' in changes and hasattr(sound, 'min_command_level'):
            sound.min_command_level = changes['voice.min_command_level']
        for kind in ('voice', 'sound', 'music'):
            if f'voice.{kind}_volume' in changes and hasattr(sound, f'{kind}_volume'):
                setattr(sound, f'{kind}_volume', changes[f'voice.{kind}_volume'])
        if 'voice.silence_seconds' in changes and hasattr(sound, 'silence_seconds'):
            sound.silence_seconds = changes['voice.silence_seconds']
        if 'voice.llm_timeout' in changes and hasattr(sound, 'llm_timeout'):
            sound.llm_timeout = changes['voice.llm_timeout']
        if 'general.robot_name' in changes and hasattr(sound, 'name'):
            sound.name = changes['general.robot_name']

    @property
    def LIDAR(self):
        """The lidar interface (scans, distances, scan picture), sharing the robot's ROS connection."""
        with self._interface_lock:
            if self._lidar is None:
                self._lidar = LidarInterface(node=self.node)
            return self._lidar

    @property
    def MAPPING(self):
        """The mapping interface (SLAM map, position, object tagging), using the robot's lidar and camera."""
        lidar = self.LIDAR
        with self._interface_lock:
            if self._mapping is None:
                self._mapping = MappingInterface(lidar=lidar, camera=self.CAMERA, node=self.node, robot=self)
            return self._mapping

    # Lidar shortcuts, so robot.get_distance_ahead() works without going through robot.LIDAR
    def get_distance(self, angle=0, width=20):
        """Nearest obstacle in metres inside a cone (see LidarInterface.get_distance)."""
        return self.LIDAR.get_distance(angle, width)

    def get_distance_ahead(self, width=20):
        """Nearest obstacle straight ahead in metres."""
        return self.LIDAR.get_distance_ahead(width)

    def get_distance_behind(self, width=20):
        """Nearest obstacle behind in metres."""
        return self.LIDAR.get_distance_behind(width)

    def get_distance_left(self, width=20):
        """Nearest obstacle on the left in metres."""
        return self.LIDAR.get_distance_left(width)

    def get_distance_right(self, width=20):
        """Nearest obstacle on the right in metres."""
        return self.LIDAR.get_distance_right(width)

    # Line follower shortcuts, so robot.get_line_sensors() works without going through robot.LINE_FOLLOWER
    def get_line_sensors(self):
        """[far left, centre left, centre right, far right], True where the line is seen (None if unreadable)."""
        return self.LINE_FOLLOWER.read()

    def get_line_position(self):
        """Where the line is under the robot: -1.0 far left to 1.0 far right, None if it can't be seen."""
        return self.LINE_FOLLOWER.get_line_position()

    #---TASK AND ROUTINE STATE------------------------------------------------------------
    # Every change to self.task and self.routine happens inside "with self.state_lock:", so two threads can never
    # change them at the same moment (e.g. the dashboard's Stop and a routine resuming after a behaviour).
    def set_task(self, name):
        """Marks a task as running. Call it at the top of a task, e.g. self.set_task('automated_search')."""
        with self.state_lock:
            if self.is_shutdown:
                raise RuntimeError("the robot has been shut down")
            self._check_cancelled()
            self.task = name
        self.logger.info(f"Task started: {name}")

    def set_routine(self, name):
        """
        Marks a routine as running. Call it at the top of a routine, e.g. self.set_routine('face_tracking').
        If the task calling the routine has been stopped, this raises RunCancelled, which ends the task too.
        """
        with self.state_lock:
            if self.is_shutdown:
                raise RuntimeError("the robot has been shut down")
            self._check_cancelled()
            self._check_uses_wheels()
            self.routine = name

    def stop_task(self):
        """
        Stops everything the robot is doing: the behaviours, the routine and any held dashboard button. The
        dashboard's Stop button and the voice command "stop" call this. A behaviour with uses_wheels = False can call
        it too, e.g. to stop the robot when someone holds up a hand. A task also calls it itself when it finishes.
        """
        mine = self._my_run()
        if mine is not None and mine.cancelled:
            return # an old task cleaning up: whatever is running now isn't its to stop
        with self.state_lock:
            stopped = self.task
            if mine is None or not mine.uses_wheels: # somebody else stopping it, not the task finishing
                self._stop_presses += 1
                self._cancel_run()
            self.task = None
            if not self.is_shutdown:
                self.routine = "Ready"
        if stopped:
            self.logger.info(f"Task stopped: {stopped}")
        self.stop_routine()
        with self._hold_lock:
            self._hold = (None, 0) # ends any held dashboard button
        if not self.is_shutdown:
            self.cancel_motion()

    def stop_routine(self):
        """
        Ends the current routine (its loop sees self.routine change) and stops the wheels. A routine calls this in
        its 'finally' block when it finishes. It doesn't end a held dashboard button - stop_task() does that.
        """
        if self.is_shutdown:
            return # shutdown() has already stopped everything
        with self.state_lock:
            mine = self._my_run()
            if mine is not None and (mine.cancelled or not mine.uses_wheels):
                return # an old routine cleaning up: Stop has already done this, and something new may be running
            self.routine = "Ready"
        self.stop()

    @property
    def is_busy(self):
        """True while a task or routine is running (or paused)."""
        return self._running() is not None or self.task is not None or self.routine not in ("Ready", "Shutdown")

    #---RUNS: CANCEL, PAUSE AND RESUME-------------------------------------------------
    @staticmethod
    def _my_run():
        """The Run this thread belongs to, or None (e.g. a Flask request, the voice agent or a behaviour)."""
        return getattr(threading.current_thread(), 'robot_run', None)

    def _running(self):
        """The Run going on now (it may be paused), or None."""
        run = self._run
        return run if run is not None and not run.cancelled and not run.finished else None

    def _check_cancelled(self):
        """Raises RunCancelled if this thread's task or routine has been stopped."""
        run = self._my_run()
        if run is not None and run.cancelled:
            raise RunCancelled(f"{run.name} was stopped")

    def _check_uses_wheels(self):
        """Raises an error in a behaviour that said it doesn't use the wheels."""
        run = self._my_run()
        if run is not None and not run.uses_wheels:
            raise RuntimeError(f"{run.name} has uses_wheels = False, so it can't drive or call routines")

    def _cancel_run(self):
        """Cancels the current Run and ends any pause. Only call it with state_lock held."""
        if self._run is not None:
            self._run.cancelled = True
        self._end_pause()

    def _end_pause(self):
        """Only call it with state_lock held."""
        if self.pause_reason is not None:
            self._held_seconds += time.monotonic() - self._pause_began
            self.pause_reason = None

    @property
    def is_latest_run(self):
        """False in an old task or routine once something newer has been started: it must leave the camera's
        detectors alone while it cleans up."""
        run = self._my_run()
        return run is None or not run.replaced

    @property
    def paused(self):
        """True while the running task or routine is paused."""
        return self.pause_reason is not None

    def pause(self, reason='button'):
        """
        Pauses the task or routine started with start_task / start_routine: the wheels stop, and it waits at its next
        loop check or wheel command until resume(). Time spent paused doesn't count toward time limits.

        Returns:
            bool: True if it is now paused, False if there was nothing to pause.
        """
        with self.state_lock:
            if self.is_shutdown or self._running() is None:
                return False
            if self.pause_reason is not None:
                return True
            self._pause_began = time.monotonic()
            self.pause_reason = reason
            name = self._run.name
        self.logger.info(f"Paused {name} ({reason})")
        self.cancel_motion() # stops the wheels. A move() in the routine or behaviour waits, then finishes.
        return True

    def resume(self):
        """
        Carries on after pause().

        Returns:
            bool: False if nothing was paused, or someone is still holding a dashboard button.
        """
        with self.state_lock:
            if self.pause_reason is None or self._hold[0] is not None:
                return False
            self._end_pause()
            name = self._run.name
        self.logger.info(f"Resumed {name}")
        return True

    def run_state(self):
        """
        For the dashboard: what is running and whether it is paused.

        Returns:
            dict: {'running': the task's or routine's name or None, 'pause_reason': e.g. 'manual driving' or None,
                   'last': {'name', 'result'} of the one that ended most recently, or None,
                   'behaviours': the names of the behaviours being played, most important first,
                   'in_control': the one that has the wheels or None, 'reason': why it does, e.g. 'line seen'}
        """
        with self.state_lock:
            run, last = self._running(), self._run
            ended = last is not None and run is None
            state = {'running': run and run.name, 'pause_reason': self.pause_reason,
                     'last': {'name': last.name, 'result': last.result or 'was stopped'} if ended else None}
        manager = run.manager if run else None
        in_control = manager.in_control if manager else None
        return {**state, 'behaviours': manager.names if manager else [],
                'in_control': in_control.behaviour.name if in_control else None,
                'reason': manager.reason if in_control else ''}

    def wait_while_paused(self):
        """
        Waits here while the robot is paused. Routines and tasks do this at the top of their loop (see
        routine_running and task_running), and every wheel command does it too. Raises RunCancelled if Stop has been
        pressed. Does nothing on a thread that isn't a task or routine, such as a person driving.
        """
        run = self._my_run()
        if run is None:
            return
        while True:
            self._check_cancelled()
            if not self.paused:
                return
            time.sleep(0.05)

    def run_clock(self):
        """
        A clock in seconds that stands still while the robot is paused. Use it for time limits instead of time.time():

            endtime = self.run_clock() + timelimit

        Only routines and behaviours are paused, so for anything else (e.g. a spoken move while the robot is paused) it is
        an ordinary clock. Never compare times from the two.
        """
        if self._my_run() is None:
            return time.monotonic()
        with self.state_lock:
            now = self._pause_began if self.pause_reason is not None else time.monotonic()
            return now - self._held_seconds

    def task_running(self, name, endtime):
        """
        The loop check for a task. Waits while paused, and is False once the task is stopped or out of time:

            endtime = self.run_clock() + timelimit
            while self.task_running('automated_search', endtime):
        """
        self.wait_while_paused()
        return self.task == name and self.run_clock() < endtime

    #---STARTING TASKS AND ROUTINES ON THEIR OWN THREAD---------------------------------
    # A task or routine is a loop that runs until it is finished. Run straight from a Flask request or the voice
    # agent, it would block them (the dashboard would freeze and "stop" couldn't be heard), so these run it on a
    # new thread instead. Only one runs at a time: starting a new one stops the old one first. The exception is while
    # behaviours are being played: then it joins them as a guest (see behaviourmanager.py), and they carry on after it.
    @property
    def _manager(self):
        """The BehaviourManager while behaviours are being played, or None."""
        run = self._running()
        return run.manager if run is not None else None

    @property
    def behaviours(self):
        """The names of the behaviours being played, most important first."""
        manager = self._manager
        return manager.names if manager is not None else []

    def play_behaviours(self, chosen, when_done=None):
        """
        Plays some behaviours together until their goals are reached or Stop is pressed, and returns straight away.

            ROBOT.play_behaviours([('stay_within_quadrant', {'degrees': 90}), 'explore'])

        Args:
            chosen (list): Most important first. Each is a name, or (name, {setting: value}).
            when_done (function, optional): Called with no arguments when they end.

        Returns:
            Thread: The thread the manager runs on, or None if Stop was pressed before it could start.
        """
        chosen = [(item, {}) if isinstance(item, str) else item for item in chosen]
        names = [name for name, _ in chosen]
        if not names:
            raise ValueError("Choose at least one behaviour")
        for name in names:
            if name not in self.BEHAVIOURS:
                raise ValueError(f"No behaviour called {name!r}. There are: {', '.join(self.BEHAVIOURS)}")
            if names.count(name) > 1:
                raise ValueError(f"{name} is there twice")
        manager = BehaviourManager(self, [self.BEHAVIOURS[name](self, **settings) for name, settings in chosen])
        return self._start_worker(names[0] if len(names) == 1 else 'behaviours', when_done, {}, manager)

    def _add_guest(self, entry):
        """Adds an Entry to the behaviours being played. False if there aren't any."""
        manager = self._manager
        if manager is None:
            return False
        if self._my_run() is not None:
            raise RuntimeError(f"call it directly inside a behaviour: self.robot.{entry.behaviour.name}()")
        return manager.add_guest(entry)

    def do_spoken(self, name, function):
        """
        Does a spoken action that moves the robot, e.g. "turn left", and waits for it to finish. While behaviours are
        being played it interrupts the robot's goal, but not a safety behaviour.

        Args:
            name (str): What it is, shown on the dashboard.
            function (function): Does the action.

        Returns:
            bool: False if it was interrupted, or stopped before it finished.
        """
        entry = Entry(Guest(self, name, function), once=True, spoken=True)
        if self.paused or not self._add_guest(entry): # while paused, a person is in charge
            function()
            return True
        entry.join()
        if entry.error is not None:
            raise entry.error
        return entry.completed

    def cancel_act(self, run):
        """Used by the BehaviourManager: cancels a behaviour's act() and stops the wheels if they were its."""
        with self.state_lock:
            run.cancelled = True
            if run.uses_wheels and not self.is_shutdown and not run.parent.cancelled:
                self.task, self.routine = None, "Ready"
        if run.uses_wheels and not run.parent.cancelled:
            self.cancel_motion()

    def finish_act(self, run):
        """Used by the BehaviourManager on the act()'s own thread when it ends."""
        with self.state_lock:
            if run.uses_wheels and not run.cancelled:
                self.task = None
        self.stop_routine() # does nothing if it was cancelled

    def start_task(self, name, when_done=None, **settings):
        """
        Starts a goal behaviour (or a method listed in TASKS) on its own thread and returns straight away, e.g.
        ROBOT.start_task('automated_search', timelimit=60).

        Args:
            name (str): The task's name.
            when_done (function, optional): Called with no arguments when the task ends.
            **settings: Passed to the task.

        Returns:
            Thread: The thread it runs on, or None if Stop was pressed before it could start.
        """
        if name in self.GOAL_BEHAVIOURS:
            if self._manager is not None:
                entry = Entry(self.GOAL_BEHAVIOURS[name](self, **settings), when_done=when_done)
                if self._add_guest(entry):
                    return entry
            return self.play_behaviours([(name, settings)], when_done)
        if name not in self.TASKS:
            names = [*self.GOAL_BEHAVIOURS, *self.TASKS]
            raise ValueError(f"No task called {name!r}. There are: {', '.join(names) or 'none'}")
        return self._start_function(name, when_done, settings)

    def start_routine(self, name, when_done=None, **settings):
        """
        Starts a routine (one of ROUTINES) on its own thread and returns straight away, e.g.
        ROBOT.start_routine('face_tracking', timelimit=20).
        """
        routines = getattr(self, 'ROUTINES', [])
        if name not in routines:
            raise ValueError(f"No routine called {name!r}. There are: {', '.join(routines) or 'none'}")
        return self._start_function(name, when_done, settings)

    def _start_function(self, name, when_done, settings):
        if self._manager is not None:
            guest = Guest(self, name, lambda: getattr(self, name)(**settings))
            entry = Entry(guest, once=True, when_done=when_done)
            if self._add_guest(entry):
                return entry
        return self._start_worker(name, when_done, settings)

    def _start_worker(self, name, when_done, settings, manager=None):
        if self.is_shutdown:
            raise RuntimeError("the robot has been shut down")
        function = manager.run if manager is not None else getattr(self, name)
        run = Run(name, manager=manager)
        def work():
            result = 'ended'
            try:
                function(**settings)
                result = 'was stopped' if run.cancelled else 'finished'
            except RunCancelled:
                result = 'was stopped'
            except Exception as e:
                result = f"stopped because of an error: {describe_crash(e)}"
                self.logger.error(f"{name} {result}", exc_info=True)
            finally:
                with self.state_lock:
                    if not run.cancelled:
                        self.task = None
                self.stop_routine() # in case its own clean-up didn't
                self.logger.info(f"{name} {result}")
                with self.state_lock:
                    run.result = result
                    run.finished = True
                    if self._run is run:
                        self._end_pause()
                if when_done:
                    when_done()
        with self._start_lock:
            self._check_cancelled() # a task that has been stopped can't start anything
            self.stop_task() # a new command replaces the current one
            with self.state_lock:
                self._cancel_run() # also when a task starts its own replacement
                stop_presses = self._stop_presses
            old = self._worker
            if old is not None and old.is_alive() and old is not threading.current_thread():
                old.join(timeout=3) # let the old one finish its clean-up first
            worker = threading.Thread(target=work, name=name, daemon=True)
            worker.robot_run = run # how the methods above know which Run a thread belongs to
            with self.state_lock:
                if self.is_shutdown or self._stop_presses != stop_presses:
                    self.logger.info(f"{name} wasn't started: Stop was pressed")
                    return None
                if self._run is not None:
                    self._run.replaced = True
                self._run, self._worker = run, worker
            worker.start()
            return worker

    #---MOVEMENT CONTROL----------------------------------------------------------------
    def set_velocity(self, linear_x=0.0, linear_y=0.0, angular_z=0.0):
        """
        Sends a velocity command (see ClawPi.set_velocity). While a behaviour is in control, commands from anything that
        isn't a behaviour or routine are ignored, unless the robot is paused so that a person can drive.
        In a task or routine it waits while the robot is paused, and raises RunCancelled once it has been stopped.
        """
        self._drive(super().set_velocity, linear_x, linear_y, angular_z)

    def set_motor_speeds(self, m1, m2, m3, m4):
        """Sets the four wheel motors directly (see ClawPi.set_motor_speeds), with the same checks as set_velocity."""
        self._drive(super().set_motor_speeds, m1, m2, m3, m4)

    def _drive(self, send, *speeds):
        """Sends a wheel command if this thread is allowed to drive."""
        run = self._my_run()
        self._check_uses_wheels()
        while True:
            self.wait_while_paused()
            with self._wheel_lock:
                if run is not None and (run.cancelled or self.paused):
                    continue # Stop or Pause was pressed just now: wait_while_paused deals with it
                if self._may_drive():
                    send(*speeds)
                return

    def _may_drive(self):
        """False for e.g. a Flask request while a behaviour is in control."""
        manager = self._manager
        return self._my_run() is not None or manager is None or self.paused or manager.in_control is None

    def stop(self):
        """Stops the wheels. Whatever is running may start them again: to end it too, use stop_task()."""
        run = self._my_run()
        with self._wheel_lock:
            if not self.is_shutdown:
                if run is not None and (run.cancelled or self.paused or not run.uses_wheels):
                    return # already stopped, and someone else may be driving now
            super().stop()

    def cancel_motion(self):
        """Stops the wheels whatever is driving them, and cuts short a move() or rotate_degrees(). One that belongs to
        a task or routine carries on afterwards unless the task or routine is stopped or paused."""
        self.stop_count += 1
        with self._wheel_lock:
            ClawPi.stop(self)

    def _motion_cancelled(self, stops):
        # In a task or routine, Stop raises RunCancelled (see _drive) and Pause waits, so stop_count isn't used there
        return self._my_run() is None and self.stop_count != stops

    #---DASHBOARD HOLD CONTROLS-------------------------------------------------------
    def hold_action(self, action):
        """
        Starts (or keeps going) a dashboard hold-down action, e.g. 'forward', 'camera_up' or 'claw_open'.
        The action stops by itself HOLD_TIMEOUT seconds after the last call, so call this again
        (the dashboard does every 0.5 s) for as long as the button is held, and release_hold() when let go.
        A person pressing a button takes over: whatever is running is paused until someone presses Resume. Behaviours
        don't act while it is paused, so there is no boundary or obstacle protection while a person is driving.

        Returns:
            bool: False if the action isn't known.
        """
        if action not in HOLD_ACTIONS or self.is_shutdown:
            return False
        if not self.pause('manual driving') and self.is_busy:
            # Called directly instead of with start_task / start_routine, so it can't be paused
            self.logger.info(f"Dashboard {action} pressed: stopping {self.task or self.routine}")
            self.stop_task()
        with self._hold_lock:
            pressed = self._hold[0] != action # a new press, not a 0.5 s repeat
            if pressed:
                self.logger.info(f"Dashboard hold: {action}")
            self._hold = (action, time.time() + HOLD_TIMEOUT)
        if pressed:
            self.override_voice(stop_wheels=action in HOLD_DRIVES) # the dashboard wins over voice commands
        return True

    def override_voice(self, stop_wheels=True):
        """
        A person has taken over (a dashboard button, or "stop"), so the voice agent drops any spoken command it is
        still working on or has queued: it checks override_count before each step. stop_wheels also cuts short a
        spoken move or turn that is running.
        """
        self.override_count += 1
        self.interrupt_spoken(stop_wheels)

    def interrupt_spoken(self, stop_wheels=True):
        """
        Cuts short the spoken action that is running (a move, turn, claw...), e.g. because a newer spoken command
        has arrived. Unlike override_voice, the voice agent doesn't drop its other commands. stop_wheels also stops
        a spoken move or turn that isn't being played as a behaviour.
        """
        manager = self._manager
        if manager is not None:
            manager.drop_spoken()
        if stop_wheels and not self.is_shutdown:
            self.cancel_motion()

    @property
    def dashboard_driving(self):
        """True while a dashboard drive button (forward, turn_left...) is held."""
        return self._hold[0] in HOLD_DRIVES

    def release_hold(self, deadline=None):
        """Stops the held dashboard action. Wheels stop; the camera and claw stay where they are."""
        with self._hold_lock:
            if deadline is not None and self._hold[1] != deadline:
                return # a newer press arrived, leave it running
            if self._hold[0] is not None:
                self.logger.info(f"Dashboard release: {self._hold[0]}")
            self._hold = (None, 0)
        if not self.is_shutdown:
            self.stop()

    def _hold_loop(self):
        """Runs in the background: moves whatever is held, and stops it if the dashboard goes quiet."""
        period = 1.0 / HOLD_RATE_HZ
        while not self._hold_quit.wait(period):
            with self._hold_lock:
                action, deadline = self._hold
            if action is None:
                continue
            if time.time() > deadline:
                self.logger.warning(f"{action} stopped: no word from the dashboard for {HOLD_TIMEOUT} s")
                self.release_hold(deadline)
                continue
            try:
                self._hold_step(action, period)
            except Exception as e:
                self.logger.error(f"{action} failed: {e}")
                self.release_hold()

    def hold_velocity(self, action):
        """The (forward m/s, left m/s, anticlockwise rad/s) of a held dashboard drive button, at the current speeds."""
        forward, left, turn = HOLD_DRIVES[action]
        left_speed = left * self.DRIVE_SPEED
        turn_speed = -left_speed / ORBIT_RADIUS if turn is None else turn * self.TURN_SPEED
        return forward * self.DRIVE_SPEED, left_speed, turn_speed

    def _hold_step(self, action, period):
        """One small step of a held action."""
        if action in HOLD_DRIVES:
            with self._wheel_lock:
                if self._hold[0] == action: # not if it was let go just now
                    self.set_velocity(*self.hold_velocity(action)) # resent every step so the wheels keep going
        elif action in HOLD_CAMERA:
            pan_dir, tilt_dir = HOLD_CAMERA[action]
            step = CAMERA_SPEED * period
            self.point_camera(self.camera_pan + pan_dir * step, self.camera_tilt + tilt_dir * step, duration=period)
        elif action in HOLD_CLAW:
            servo, direction, low, high = HOLD_CLAW[action]
            pulse = self.get_servo_position(servo)
            if pulse is None:
                # Nothing sent to this servo yet, so where it is is unknown (guessing an end made the first
                # press do nothing). Head for the end the button points at, at the usual hold speed.
                target = high if direction > 0 else low
                self.set_servo(servo, target, duration=(high - low) / CLAW_SPEED)
                return
            new_pulse = max(low, min(high, pulse + direction * CLAW_SPEED * period))
            if new_pulse != pulse:
                self.set_servo(servo, new_pulse, duration=period)

    def get_camera_angles(self):
        """The camera's current (pan, tilt) in whole degrees."""
        return round(self.camera_pan), round(self.camera_tilt)

    def point_camera(self, pan, tilt, duration=0.2):
        """
        Points the camera at (pan, tilt) degrees, kept inside the angles the gimbal can reach, and remembers it.
        Positive pan = left, positive tilt = up. Nothing is sent if the camera is already there (e.g. at a limit).

        Returns:
            tuple: The camera's new (pan, tilt) in degrees.
        """
        pan = max(PAN_RANGE[0], min(PAN_RANGE[1], pan))
        tilt = max(TILT_RANGE[0], min(TILT_RANGE[1], tilt))
        if (pan, tilt) != (self.camera_pan, self.camera_tilt):
            self.camera_pan, self.camera_tilt = pan, tilt
            self.set_camera(pan, tilt, duration=duration)
        return self.get_camera_angles()

    def centre_camera_view(self):
        """
        Points the camera straight ahead (pan 0, tilt 0) and remembers it, so the dashboard's
        hold-down pan/tilt buttons carry on from the centre. Ends any held dashboard action first.

        Returns:
            tuple: The camera's new (pan, tilt) in degrees.
        """
        self.release_hold()
        self.camera_pan, self.camera_tilt = 0, 0
        self.set_camera(0, 0, duration=0.2)
        return self.get_camera_angles()

    def set_led_colour(self, colour=None):
        """
        Shows a colour on the robot's two RGB LEDs.

        Args:
            colour (str, optional): A colour name such as 'red' or 'blue'. None turns the LEDs off.
        """
        self.turn_on_led(*LED_COLOURS.get(colour, (0, 0, 0)))

    #---SHUTDOWN------------------------------------------------------------------------
    def emergency_shutdown(self, reason):
        """
        Shuts the whole robot down because something went wrong, e.g. a routine crashed. Routines, tasks and
        behaviours call this from their 'except' block. It only runs once, even if several things fail.

        Args:
            reason (str): What went wrong. Kept in self.shutdown_reason, so the dashboard can show it.
        """
        with self.state_lock:
            if self.is_shutdown:
                return
        self.shutdown_reason = reason
        self.logger.error(f"EMERGENCY SHUTDOWN: {reason}")
        self.shutdown()

    def shutdown(self):
        """
        Safely powers down all systems: stops behaviours, the task and routine, the motors and the background
        camera threads, and clears the LEDs. Always call this when exiting the script to prevent hardware damage.
        Calling it again does nothing.
        """
        with self.state_lock:
            if self.is_shutdown:
                return
            self.is_shutdown = True # from now on nothing new can start, and clean-up code knows not to run
            self._cancel_run()
            self.task = None
            self.routine = "Shutdown"
        self.logger.info("Shutting down")
        if self.CONFIG is not None:
            self.CONFIG.remove_listener(self.apply_config) # setting changes no longer go to this robot
        self.cancel_motion() # any manoeuvre ends within one step
        # Wait for the routine or behaviours to end before anything they use is stopped
        worker = self._worker
        if worker is not None and self._my_run() is None: # not if one of them is shutting the robot down
            worker.join(timeout=3.0)
            if worker.is_alive():
                self.logger.error(f"{worker.name} didn't stop within 3 s")
        self._hold_quit.set() # end the dashboard safety loop before the ROS connection goes
        if self._hold_thread is not threading.current_thread():
            self._hold_thread.join(timeout=1.0)
        self.SOUND.stop_wake_word_watch()
        self.SOUND.stop_listening() # no more voice commands once the robot is shutting down (it can still speak)
        # Stop in reverse order of creation: mapping uses the lidar and camera, which all use the ROS connection
        if self._mapping is not None:
            self._mapping.stop()
        if self._lidar is not None:
            self._lidar.stop()
        self.CAMERA.end_detection()
        self.CAMERA.stop()
        self.LINE_FOLLOWER.close()
        self.turn_off_led()
        super().shutdown() # releases the ROS connection
        return

# TEST ROBOT CODE (the routines and behaviours are tested in robot.py)
if __name__ == '__main__':
    ROBOT = RobotInterface()

    try:
        ROBOT.stop()
        print("\033c")
        input("Press Enter to Start: ")

        ROBOT.center_camera()
        ROBOT.SOUND.say("Robot ready")
        print("Line follower:", ROBOT.get_line_sensors())

    except KeyboardInterrupt:
        # Failsafe if you cancel the script mid-movement!
        print("\n[!] Interrupted by user.")
    finally:
        # Guarantee the robot stops moving and shuts down cleanly
        ROBOT.shutdown()
        sys.exit(0)
