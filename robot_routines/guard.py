# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.guard(...). `self` is the robot.
#
# Stays in one place and watches all round with the lidar. When something comes close, it turns to face it, beeps,
# lights its LEDs red and shows an evil face on its screen. It keeps facing it until it goes away. It only ever turns on the spot.
#
# It can't tell a person from a wall or a chair: anything closer than radius counts. Put it in an open space, or use a
# radius smaller than the distance to the nearest wall.
import math, time

from .routine_tools import PID, routine_running

NAME = 'guard'
CHECK_PERIOD = 0.05     # seconds between checks (a new scan comes about 6 times a second)
NO_READINGS_TIME = 2.0  # seconds without any lidar readings before it gives up
GONE_TIME = 1.0         # seconds with nothing close before the alarm ends, so one missed scan doesn't set it off again

# Turning to face it
TURN_KP = 1.5           # turn speed (radians per second) for each radian it is off to the side
MAX_TURN = 1.2          # radians per second
CLOSE_ENOUGH_ANGLE = 8  # degrees: it doesn't turn for less than this


def guard(self, timelimit=120, radius=80, alarm=True):
    """
    Stays in place and turns to face anything that comes close.

    Args:
        timelimit (int/float): Seconds to stand guard for. Defaults to 120.
        radius (int/float): How close something has to come, in cm from the lidar (the middle of the robot). It has to
                            be less than the distance to the nearest wall. Defaults to 80.
        alarm (bool): Beep, light the LEDs red and show an evil face when something comes close. Defaults to True.

    Returns:
        dict: 'result' says why it ended: 'time limit' or 'no lidar readings'. 'intruders' is how many times something
              came close.
    """
    if radius <= 0:
        raise ValueError("radius has to be more than 0")
    if self.LIDAR.status != "Running": # starts the lidar if nothing has used it yet, which can take a few seconds
        raise RuntimeError("the lidar isn't running, so it can't stand guard")

    self.set_routine(NAME)
    last_close = None # when something was last close, or None while all is quiet
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'intruders': 0}

    try:
        turning = PID(kp=TURN_KP, limit=MAX_TURN)
        endtime = self.run_clock() + timelimit
        last_reading = self.run_clock()

        while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
            now = self.run_clock()
            nearest = self.LIDAR.get_nearest() # all round: {'found', 'distance' in metres, 'angle' in degrees}

            if nearest is None:
                self.stop() # nothing to steer by
                if now - last_reading > NO_READINGS_TIME:
                    data['result'] = 'no lidar readings'
                    break

            elif nearest['found'] and nearest['distance'] * 100 < radius:
                last_reading = now
                angle = nearest['angle'] # positive = left, the same as turning
                if last_close is None: # it has only just come close
                    data['intruders'] += 1
                    self.logger.info(f"Something {nearest['distance'] * 100:.0f} cm away at {angle:.0f} degrees")
                    if alarm:
                        start_alarm(self)
                last_close = now
                turn = turning.update(math.radians(angle), now) if abs(angle) > CLOSE_ENOUGH_ANGLE else 0
                self.set_velocity(angular_z=turn)

            else: # nothing close
                last_reading = now
                self.stop()
                turning.reset()
                if last_close is not None and now - last_close > GONE_TIME:
                    last_close = None
                    if alarm:
                        end_alarm(self)

            time.sleep(CHECK_PERIOD)

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        if alarm and last_close is not None and self.is_latest_run and not self.is_shutdown:
            end_alarm(self)
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}, {data['intruders']} intruders")
    data['endtime'] = time.time()
    return data


def start_alarm(robot):
    """Beeps, lights the LEDs red and shows an evil face."""
    robot.beep(repeat=2)
    robot.set_led_colour('red')
    robot.show_emotion('evil', seconds=0) # 0 = until end_alarm()


def end_alarm(robot):
    """Turns the LEDs and the face off again."""
    robot.set_led_colour()
    robot.stop_emotion()
