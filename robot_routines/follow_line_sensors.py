# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.follow_line_sensors(...). `self` is the robot.
#
# Follows a line on the floor with the four infrared sensors under the front of the robot. The camera isn't used.
#
#   On the line:   steers toward the sensors that see it, and slows down as it nears the outer ones.
#   At a junction: does what at_junction says. Three sensors in a row look like a junction, so a SQUARE corner is one
#                  too. Make the corners of a loop curved, or use at_junction='left' or 'right'.
#   Lost the line: creeps forward (there may be a gap in it), then looks to one side and the other, then gives up.
#
# Held in the air, the sensors see dark, which looks like a junction with a dark line. Test it on the floor.
import math, time

from .routine_tools import clamp, routine_running

NAME = 'follow_line_sensors'
CHECK_PERIOD = 0.02      # seconds between readings

# Steering
CURVE = 6.0              # how sharply it steers: radians turned per metre driven, with the line under an outer sensor
SLOW_DOWN = 0.6          # how much slower it goes with the line under an outer sensor (0 = no slower, 1 = stops)

# Junctions
JUNCTION_READINGS = 3    # readings in a row that have to show a junction, so one odd reading doesn't count
FORWARD_DISTANCE = 0.085 # metres from the sensors to the middle of the robot, which has to be over the junction to turn
TURN_SPEED = 1.0         # radians per second, also used to look for the line
TURN_IGNORE = 45         # degrees turned before looking for the new line, or it would see the old one
TURN_FURTHEST = 135      # degrees turned before deciding there is no line that way
COOLDOWN = 0.5           # seconds after a junction before it can see another

# Looking for a lost line
CREEP_TIME, CREEP_SPEED = 0.5, 0.08 # seconds, m/s
LOOK_ANGLE = 90          # degrees to look each way
NO_READINGS_TIME = 1.0   # seconds without any sensor readings before it gives up


def follow_line_sensors(self, timelimit=60, speed=0.15, at_junction='stop', mode='dark_line'):
    """
    Follows a line on the floor using the line sensors under the robot.

    Args:
        timelimit (int/float): Seconds to follow it for. Defaults to 60.
        speed (float): Speed on a straight line, in m/s. Defaults to 0.15.
        at_junction (str): What to do where lines cross or meet: 'stop', 'straight', 'left' or 'right'.
        mode (str): 'dark_line' for a dark line on a light floor, 'light_line' for a light line on a dark floor.

    Returns:
        dict: 'result' says why it ended: 'junction', 'line lost', 'no sensor readings' or 'time limit'.
              'junctions' is how many it came to.
    """
    if at_junction not in ('stop', 'straight', 'left', 'right'):
        raise ValueError("at_junction has to be 'stop', 'straight', 'left' or 'right'")
    if speed <= 0:
        raise ValueError("speed has to be more than 0")
    if not self.LINE_FOLLOWER.available:
        raise RuntimeError(f"can't follow a line: {self.LINE_FOLLOWER.error}")
    if 'stay_within_quadrant' in self.run_state()['behaviours']:
        raise RuntimeError("can't follow a line while stay_within_quadrant is playing: it backs away from every line")

    mode_before = self.LINE_FOLLOWER.mode
    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'junctions': 0}

    try:
        self.LINE_FOLLOWER.set_mode(mode) # put back when finished
        endtime = self.run_clock() + timelimit
        side = 0                    # where the line was last seen: negative = left, positive = right
        junction_readings = 0
        ignore_junctions_until = 0

        while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
            line = self.LINE_FOLLOWER.get_line_data() # one reading of all four sensors

            if line['sensors'] is None:
                self.stop() # driving blind
                if not wait_for_readings(self, endtime):
                    data['result'] = 'no sensor readings'
                    break
                continue

            # A junction?
            junction_readings = junction_readings + 1 if line['junction'] else 0
            if junction_readings >= JUNCTION_READINGS and self.run_clock() > ignore_junctions_until:
                data['junctions'] += 1
                self.logger.info(f"Junction {data['junctions']}: {at_junction}")
                if at_junction == 'stop':
                    data['result'] = 'junction'
                    break
                cross_junction(self, at_junction, speed, endtime)
                junction_readings, side = 0, 0
                ignore_junctions_until = self.run_clock() + COOLDOWN
                continue

            # Follow the line, or look for it
            if line['on_line']:
                side = line['position']
                forward, turn = steer(side, speed)
                self.set_velocity(linear_x=forward, angular_z=turn)
            elif not find_line(self, side, endtime):
                if routine_running(self, NAME, endtime): # it gave up, rather than running out of time
                    data['result'] = 'line lost'
                break
            time.sleep(CHECK_PERIOD)

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        if self.is_latest_run: # otherwise something newer is using the sensors
            self.LINE_FOLLOWER.set_mode(mode_before)
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}")
    data['endtime'] = time.time()
    return data


def steer(position, speed):
    """
    How to drive with the line at this position (-1 = far left sensor, 1 = far right).

    Returns:
        tuple: (forward speed in m/s, turn speed in radians per second, positive = left)
    """
    return speed * (1 - SLOW_DOWN * abs(position)), -position * CURVE * speed


def drive_until(robot, seconds, endtime, found, forward=0.0, turn=0.0):
    """
    Drives for some seconds, or until found(sensors) is True.

    Returns:
        bool: True if it was found, False if the time ran out.
    """
    end = min(endtime, robot.run_clock() + seconds)
    while routine_running(robot, NAME, end):
        sensors = robot.LINE_FOLLOWER.read()
        if sensors is not None and found(sensors):
            return True
        if sensors is None:
            robot.stop() # driving blind
        else:
            robot.set_velocity(linear_x=forward, angular_z=turn)
        time.sleep(CHECK_PERIOD)
    robot.stop()
    return False


def turn_until(robot, degrees, endtime, found):
    """Turns on the spot (positive = left) until found(sensors) is True, or it has turned that far."""
    seconds = math.radians(abs(degrees)) / TURN_SPEED
    return drive_until(robot, seconds, endtime, found, turn=math.copysign(TURN_SPEED, degrees))


def wait_for_readings(robot, endtime):
    """Waits a moment for the sensors to answer again. Returns False if they don't."""
    return drive_until(robot, NO_READINGS_TIME, endtime, lambda sensors: True)


def cross_junction(robot, way, speed, endtime):
    """Drives over a junction, then turns 'left' or 'right' onto the next line, or carries on 'straight'."""
    speed = clamp(speed, 0.05, 0.15)
    never = lambda sensors: False
    if way == 'straight': # until the sensors are past the line that crosses
        drive_until(robot, FORWARD_DISTANCE / speed, endtime, lambda sensors: sum(sensors) < 3, forward=speed)
        return
    drive_until(robot, FORWARD_DISTANCE / speed, endtime, never, forward=speed)
    direction = 1 if way == 'left' else -1
    turn_until(robot, direction * TURN_IGNORE, endtime, never)
    turn_until(robot, direction * (TURN_FURTHEST - TURN_IGNORE), endtime, on_centre)


def find_line(robot, side, endtime):
    """
    Looks for a line that has gone out of sight.

    Args:
        side (float): Where the line was last seen: negative = left, positive = right.

    Returns:
        bool: True if it was found.
    """
    if abs(side) < 0.5: # it was in the middle: there may be a gap in it, or it is thin and between two sensors
        forward, turn = steer(side, CREEP_SPEED)
        if drive_until(robot, CREEP_TIME, endtime, any, forward=forward, turn=turn):
            return True
    first = -LOOK_ANGLE if side > 0 else LOOK_ANGLE # the side it went off to
    return turn_until(robot, first, endtime, any) or turn_until(robot, -2 * first, endtime, any)


def on_centre(sensors):
    """True if either of the middle two sensors sees the line."""
    return sensors[1] or sensors[2]
