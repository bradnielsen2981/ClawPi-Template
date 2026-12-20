# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.wander(...). `self` is the robot.
#
# Roams about using the lidar: drives forward, and when something is close in front it stops, turns on the spot toward
# the most open space and drives on.
#
# The lidar only sees things at its own height. It misses low things, table tops and stairs.
import time

from .routine_tools import routine_running

NAME = 'wander'
CHECK_PERIOD = 0.05     # seconds between checks (a new scan comes about 6 times a second)
WIDTH = 60              # degrees in front that have to be free
MARGIN = 5              # cm further than distance that has to be free after a turn, so it doesn't stop again at once
NO_READINGS_TIME = 2.0  # seconds without any lidar readings before it gives up


def wander(self, timelimit=60, speed=0.15, distance=40):
    """
    Roams about, turning toward open space when something is in the way.

    Args:
        timelimit (int/float): Seconds to wander for. Defaults to 60.
        speed (float): Speed in m/s. Defaults to 0.15.
        distance (int/float): How close to get to things before turning, in cm from the lidar (the middle of the
                              robot). Use more at higher speeds. Defaults to 40.

    Returns:
        dict: 'result' says why it ended: 'time limit' or 'no lidar readings'. 'turns' is how often it turned.
    """
    if speed <= 0 or distance <= 0:
        raise ValueError("speed and distance have to be more than 0")
    if self.LIDAR.status != "Running": # starts the lidar if nothing has used it yet, which can take a few seconds
        raise RuntimeError("the lidar isn't running, so it isn't safe to wander")

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'turns': 0}

    try:
        endtime = self.run_clock() + timelimit
        last_reading = self.run_clock()
        needed = distance # cm that have to be free in front

        while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
            ahead = self.get_distance_ahead(WIDTH) # metres

            if ahead is None:
                self.stop() # driving blind
                if self.run_clock() - last_reading > NO_READINGS_TIME:
                    data['result'] = 'no lidar readings'
                    break
                time.sleep(CHECK_PERIOD)
                continue
            last_reading = self.run_clock()

            if ahead * 100 > needed:
                needed = distance
                self.set_velocity(linear_x=speed)
                time.sleep(CHECK_PERIOD)
                continue

            # Something is in the way: stop, and look for the most open space with a scan taken standing still
            self.stop()
            needed = distance + MARGIN
            wait_for_still_scan(self)
            way = self.LIDAR.get_way_out(needed / 100, WIDTH)
            if way is None:
                time.sleep(CHECK_PERIOD) # closed in: wait for something to move
            elif way['angle']: # 0 = it has moved out of the way already
                self.logger.info(f"Turning {way['angle']:.0f} degrees, where {way['distance'] * 100:.0f} cm is free")
                self.turn_by(way['angle'])
                data['turns'] += 1
                wait_for_still_scan(self)

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}, {data['turns']} turns")
    data['endtime'] = time.time()
    return data


def wait_for_still_scan(robot):
    """Waits for a scan that was started after the robot stopped (the first to arrive may have been under way)."""
    for _ in range(2):
        robot.LIDAR.wait_for_new_scan()
