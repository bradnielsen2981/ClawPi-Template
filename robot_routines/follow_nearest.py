# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.follow_nearest(...). `self` is the robot.
#
# Follows whatever is nearest in front, using the lidar: turns to face it, drives up to it, and backs away if it comes
# too close. It can't tell a person from a wall, so start it in an open space with only the thing to follow nearby.
#
# The lidar only sees things at its own height: for a person that is their ankles. It misses low things and stairs.
import math, time

from .routine_tools import PID, routine_running

NAME = 'follow_nearest'
CHECK_PERIOD = 0.05     # seconds between checks (a new scan comes about 6 times a second)
FURTHEST = 150          # cm: anything further away than this is ignored
CLOSEST = 20            # cm: the smallest keep_distance, because the lidar is in the middle of the robot
NO_READINGS_TIME = 2.0  # seconds without any lidar readings before it gives up

# Turning to face it
TURN_KP = 1.5           # turn speed (radians per second) for each radian it is off to the side
MAX_TURN = 1.2          # radians per second
CLOSE_ENOUGH_ANGLE = 5  # degrees: it doesn't turn for less than this

# Keeping the distance
DRIVE_KP = 1.0          # speed (m/s) for each metre it is too far away
CLOSE_ENOUGH = 3        # cm: it doesn't drive for less than this
FACING = 45             # degrees: it only turns, without driving, until it faces it this closely
ROOM_BEHIND = 30        # cm that have to be free behind before it backs away


def follow_nearest(self, timelimit=60, keep_distance=40, max_speed=0.2, search_width=120):
    """
    Follows the nearest thing in front, keeping a set distance from it.

    Args:
        timelimit (int/float): Seconds to follow for. Defaults to 60.
        keep_distance (int/float): How far to stay from it, in cm from the lidar (the middle of the robot).
                                   Defaults to 40.
        max_speed (float): Fastest it drives, in m/s. Defaults to 0.2.
        search_width (int/float): How wide an area in front to look in, in degrees. Defaults to 120.

    Returns:
        dict: 'result' says why it ended: 'time limit' or 'no lidar readings'. 'found' is True if there was ever
              something to follow.
    """
    if not CLOSEST <= keep_distance < FURTHEST:
        raise ValueError(f"keep_distance has to be from {CLOSEST} to {FURTHEST - 1} cm")
    if max_speed <= 0 or not 0 < search_width <= 360:
        raise ValueError("max_speed has to be more than 0, and search_width from 1 to 360")
    if self.LIDAR.status != "Running": # starts the lidar if nothing has used it yet, which can take a few seconds
        raise RuntimeError("the lidar isn't running, so there is nothing to follow")

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'found': False}

    try:
        turning = PID(kp=TURN_KP, limit=MAX_TURN)
        driving = PID(kp=DRIVE_KP, limit=max_speed)
        endtime = self.run_clock() + timelimit
        last_reading = self.run_clock()

        while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
            now = self.run_clock()
            nearest = self.LIDAR.get_nearest(0, search_width) # {'found', 'distance' in metres, 'angle' in degrees}

            if nearest is None:
                self.stop() # driving blind
                if now - last_reading > NO_READINGS_TIME:
                    data['result'] = 'no lidar readings'
                    break
                time.sleep(CHECK_PERIOD)
                continue
            last_reading = now

            if not nearest['found'] or nearest['distance'] * 100 > FURTHEST:
                self.stop() # nothing to follow: wait for something to come near
                turning.reset()
                driving.reset()
                time.sleep(CHECK_PERIOD)
                continue
            data['found'] = True

            # Turn to face it (positive = left, the same as the lidar's angles)
            angle = nearest['angle']
            turn = turning.update(math.radians(angle), now) if abs(angle) > CLOSE_ENOUGH_ANGLE else 0

            # Drive to keep the distance: forward if it is too far away, backward if it is too close
            too_far = nearest['distance'] - keep_distance / 100
            forward = driving.update(too_far, now) if abs(too_far) * 100 > CLOSE_ENOUGH else 0
            if abs(angle) > FACING:
                forward = 0
            if forward < 0 and not self.LIDAR.is_clear(ROOM_BEHIND / 100, 180, 60):
                forward = 0

            self.set_velocity(linear_x=forward, angular_z=turn)
            time.sleep(CHECK_PERIOD)

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}")
    data['endtime'] = time.time()
    return data
