# -*- coding: utf-8 -*-
# Runs the behaviours chosen on the dashboard (or with ROBOT.play_behaviours) and decides which one is in control.
#
# The manager's thread goes round about 50 times a second. Each time it asks the behaviours, most important first,
# "do you want control?" (wants_control()). The first one that says yes gets the wheels, and its act() runs on a thread
# of its own, so it can take as long as it likes. While it acts, only MORE important behaviours are asked. If one of them
# wants control, the one acting is cancelled and the wheels stop; it gets another turn later, from the top of its act().
#
#   Behaviours with uses_wheels = False don't compete: each acts alongside whatever is in control.
#   A guest is something started by voice while behaviours are playing. It ranks just above the goal behaviours, so a
#   spoken command interrupts the robot's goal but never a safety behaviour.
#
# Stop, Pause and Resume come from RobotInterface: the whole session is one Run, and each act() has a Run inside it.
import threading, time

from robot_behaviours.base import Behaviour
from loggerinterface import get_logger
from runs import Run, RunCancelled

CHECK_PERIOD = 0.02    # seconds between checks
SLOW_CHECK = 0.05      # a wants_control() that takes longer than this is reported: it holds up all the others
HANDOVER_TIME = 0.6    # longest wait for a cancelled act() to end (a routine can be waiting 0.5 s for a camera frame)


class Guest(Behaviour):
    """A routine or a spoken command, dressed up as a behaviour that acts once."""
    def __init__(self, robot, name, function):
        self.name = name
        self.function = function
        super().__init__(robot)
    def act(self):
        self.function()


class Entry():
    """One behaviour in the manager's list."""
    def __init__(self, behaviour, once=False, spoken=False, when_done=None):
        self.behaviour = behaviour
        self.once = once             # dropped instead of started again when it is interrupted
        self.spoken = spoken         # a spoken action such as "turn left": dropped when a person takes over
        self.when_done = when_done
        self.run = self.thread = None
        self.done = False            # a goal that has been reached
        self.completed = False       # act() got to its end
        self.error = None
        self.begun = False           # its time limit has started
        self.warned = 0              # when a slow check was last reported
        self.ended = threading.Event() # only used for guests

    @property
    def acting(self):
        """True while its act() is going, even if it has been told to stop."""
        return self.thread is not None and self.thread.is_alive()

    # So start_task and start_routine can return a guest in place of a thread
    def join(self, timeout=None):
        self.ended.wait(timeout)
    def is_alive(self):
        return not self.ended.is_set()


class BehaviourManager():
    def __init__(self, robot, behaviours):
        """
        Args:
            robot (RobotInterface): The robot.
            behaviours (list): Behaviour objects, most important first.
        """
        self.robot = robot
        self.logger = get_logger('Robot.BehaviourManager') # logs/robot.log
        self.entries = [Entry(behaviour) for behaviour in behaviours]
        self.in_control = None   # the Entry that has the wheels
        self.reason = ''         # why it wanted them, e.g. 'line seen'
        self._guest = None
        self._closed = False
        self._lock = threading.Lock() # protects the guest

    @property
    def names(self):
        return [entry.behaviour.name for entry in self.entries]

    #---GUESTS (things started by voice)----------------------------------------------------
    def add_guest(self, entry):
        """Puts something in the list just above the goals, replacing any earlier guest. False if it is too late."""
        with self._lock:
            if self._closed:
                return False
            old, self._guest = self._guest, entry
        if old is not None:
            self._guest_ended(old)
        return True

    def drop_spoken(self):
        """A person has taken over: forget a spoken action that is waiting, under way or paused."""
        with self._lock:
            guest = self._guest if self._guest is not None and self._guest.spoken else None
            if guest is None:
                return
            self._guest = None
            if guest.run is not None:
                guest.run.cancelled = True
        self._guest_ended(guest)

    def _guest_ended(self, guest):
        with self._lock:
            if self._guest is guest:
                self._guest = None
            if guest.ended.is_set():
                return
            guest.ended.set()
        if guest.when_done:
            guest.when_done()

    def _order(self):
        """Every Entry, most important first, with the guest just above the first goal."""
        order, guest = list(self.entries), self._guest
        if guest is not None:
            goals = [i for i, entry in enumerate(order) if entry.behaviour.is_goal()]
            order.insert(goals[0] if goals else len(order), guest)
        return order

    #---THE MANAGER'S THREAD----------------------------------------------------------------
    def run(self):
        """Goes round until every goal is reached, something crashes, or Stop. Without a goal it runs until Stop."""
        self.logger.info(f"Playing behaviours, most important first: {', '.join(self.names)}")
        try:
            while True:
                self.robot.wait_while_paused() # raises RunCancelled on Stop
                if self._step():
                    return
                time.sleep(CHECK_PERIOD)
        finally:
            self._close()

    def _step(self):
        """One time round. Returns True when there is nothing left to do."""
        order = self._order()
        for entry in order:
            if not entry.begun: # time limits count from now. (Only this thread has the right clock for it.)
                entry.begun = True
                entry.behaviour.begin()
        current = self.in_control
        if current is not None and (current.run.finished or current not in order):
            if current.run.finished:
                if current.run.cancelled: # dropped by drop_spoken, so nothing has cleaned up after it yet
                    self.robot.cancel_act(current.run)
                self.in_control, self.reason = None, ''
            else: # a guest that has been replaced or dropped
                self._take_away()
            if current.once and (current.completed or current.error):
                self._guest_ended(current)
            elif current.done and current not in self.entries: # a goal started by voice
                self._guest_ended(current)
            order, current = self._order(), None
        for entry in order:
            if entry.error is not None:
                if entry in self.entries:
                    raise entry.error # a behaviour that has stopped working is dangerous, so everything stops
                self._guest_ended(entry)

        taken, winner = False, None
        for entry in order:
            if entry is current:
                taken = True # the ones below it have to wait
                continue
            if entry.done or (taken and entry.behaviour.uses_wheels):
                continue
            if entry.acting: # an act() without wheels, or one that hasn't noticed it was cancelled
                if entry.behaviour.uses_wheels:
                    self._report(entry, "was interrupted but its act() hasn't ended, so it can't start again yet. "
                                        "Use keep_going() as its loop check.")
                continue
            wants = self._ask(entry)
            if not wants:
                continue
            reason = wants if isinstance(wants, str) else ''
            if entry.behaviour.uses_wheels:
                winner, why, taken = entry, reason, True
            else:
                self._begin(entry, reason)
        if winner is not None:
            if current is not None:
                self._take_away()
                if current.once:
                    self._guest_ended(current)
            self.in_control, self.reason = winner, why
            self._begin(winner, why)

        goals = [entry for entry in self.entries if entry.behaviour.is_goal()]
        return bool(goals) and all(entry.done for entry in goals) and self.in_control is None and self._guest is None

    def _ask(self, entry):
        began = time.monotonic()
        wants = entry.behaviour.wants_control()
        took = time.monotonic() - began
        if took > SLOW_CHECK:
            self._report(entry, f"took {took:.2f} s in wants_control(), which holds up every behaviour. "
                                f"Put slow work in act().")
        return wants

    def _report(self, entry, problem):
        """Logs a warning about a behaviour, at most every 5 seconds."""
        if time.monotonic() - entry.warned > 5:
            entry.warned = time.monotonic()
            self.logger.warning(f"{entry.behaviour.name} {problem}")

    #---ACTING------------------------------------------------------------------------------
    def _begin(self, entry, reason):
        behaviour = entry.behaviour
        session = threading.current_thread().robot_run
        self.logger.info(f"{behaviour.name} {'takes control' if behaviour.uses_wheels else 'acts'}"
                         f"{f' ({reason})' if reason else ''}")
        entry.completed = False
        entry.run = Run(behaviour.name, parent=session, uses_wheels=behaviour.uses_wheels)
        entry.thread = threading.Thread(target=self._act, args=(entry, entry.run), daemon=True,
                                        name=f'behaviour {behaviour.name}')
        entry.thread.robot_run = entry.run
        entry.thread.start()

    def _act(self, entry, run):
        """Runs act() from start to finish, on its own thread."""
        robot, behaviour = self.robot, entry.behaviour
        try:
            if run.uses_wheels:
                robot.set_task(behaviour.name)
            behaviour.act()
            if not run.cancelled:
                entry.completed = True
                entry.done = behaviour.is_goal()
        except RunCancelled:
            pass
        except Exception as e:
            if not run.cancelled:
                entry.error = e
            self.logger.error(f"{behaviour.name} crashed: {e}", exc_info=True)
        finally:
            robot.finish_act(run)
            run.finished = True

    def _take_away(self):
        """Cancels whatever is in control, stops the wheels, and gives its act() a moment to clean up."""
        entry, self.in_control, self.reason = self.in_control, None, ''
        self.logger.info(f"{entry.behaviour.name} is interrupted")
        self.robot.cancel_act(entry.run)
        entry.thread.join(HANDOVER_TIME)
        entry.run.replaced = True # if it is still going, it must leave the camera's detectors alone from now on

    def _close(self):
        """The session is over: ends every act(), and waits for them to clean up."""
        with self._lock:
            self._closed = True
            guest = self._guest
        entries = self.entries + ([guest] if guest is not None else [])
        for entry in entries:
            if entry.run is not None and not entry.run.finished:
                self.robot.cancel_act(entry.run)
        deadline = time.monotonic() + 2
        for entry in entries:
            if entry.acting:
                entry.thread.join(max(0, deadline - time.monotonic()))
        self.in_control, self.reason = None, ''
        if guest is not None:
            self._guest_ended(guest)
