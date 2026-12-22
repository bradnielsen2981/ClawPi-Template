# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.follow_line_camera(...). `self` is the robot.
#
# Follows a line of coloured tape on the floor with the camera, tilted down to see the floor just ahead. The line
# detector looks at three thin strips near the bottom of the picture and works out which way the line goes.
#
#   On the line:     steers toward it, and slows down on sharp bends.
#   Something ahead: waits, closer than stop_distance by the lidar, until it has gone (as Hiwonder's version does).
#   Lost the line:   stops, and gives up if it doesn't see it again soon.
#   At a crossing:   stops there if stop_at_crossing is set. Crossings are found from straight edges anywhere in
#                    the picture, so floor tiles or a sharp bend in the tape can look like one: test it on your floor.
#
# The line detector keeps showing the line for a moment after losing it (sticky detections, about 1 second), so the
# robot carries on that much further before it stops.
import math, time

from .routine_tools import clamp, routine_running, using_detectors

NAME = 'follow_line_camera'
FRAME_HEIGHT = 480
LOOK_DOWN = -18          # degrees of camera tilt (Hiwonder's ENTER_POSE: servo 1 at 1300)
SETTLE_TIME = 0.5        # seconds for the camera to tilt and a new picture to arrive

# Steering (Hiwonder: 1.1 radians per second of turn for each radian the line is off, at most 1.0)
TURN_KP = 1.1
MAX_TURN = 1.0
SLOW_DOWN = 0.5          # how much slower it goes on a sharp bend (0 = no slower, 1 = stops)
SHARP_BEND = 45          # degrees off straight ahead that count as a sharp bend

LOST_TIME = 2.0          # seconds without seeing the line before giving up

# Obstacles (Hiwonder looks in a 40 degree cone ahead)
OBSTACLE_CONE = 40       # degrees
CLEAR_TIME = 0.5         # seconds the way has to stay clear before it drives on

# Crossings
CROSSING_LOW = 0.75      # a crossing this far down the picture (fraction of its height) is just ahead: stop
FRESH = 0.3              # seconds: an older crossing has been passed or was never there


def follow_line_camera(self, timelimit=60, colour='black', speed=0.15, stop_distance=0.25, stop_at_crossing=False):
    """
    Follows a line on the floor with the camera.

    Args:
        timelimit (int/float): Seconds to follow it for. Defaults to 60.
        colour (str): The line's colour name from the colour calibration. If it isn't calibrated, any dark line on
                      a light floor is followed. Defaults to 'black'.
        speed (float): Speed on a straight line, in m/s. Defaults to 0.15.
        stop_distance (float): Waits while something is closer than this ahead, in metres from the lidar (the middle
                               of the robot). 0 = don't look (and don't need the lidar). Defaults to 0.25.
        stop_at_crossing (bool): Stop where two lines cross. Defaults to False.

    Returns:
        dict: 'result' says why it ended: 'time limit', 'line lost' or 'crossing'. 'found' is True if the line
              was ever seen, and 'obstacle_stops' is how many times it waited for something in the way.
    """
    if speed <= 0:
        raise ValueError("speed has to be more than 0")
    if stop_distance < 0:
        raise ValueError("stop_distance can't be less than 0")
    if self.CAMERA.status != "Running":
        raise RuntimeError("the camera isn't running, so it can't see the line")
    lidar = None
    if stop_distance:
        lidar = self.LIDAR # the first time, the lidar can take a few seconds to start
        if lidar.status != "Running":
            raise RuntimeError("the lidar isn't running, so it can't see what is ahead (use stop_distance=0 "
                               "to follow without it)")

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'found': False, 'obstacle_stops': 0}
    line_detector = self.CAMERA.detectors['detect_line']
    settings_before = (line_detector.colour, line_detector.find_line, line_detector.find_crossing)
    camera_before = (self.camera_pan, self.camera_tilt)

    try:
        with using_detectors(self, 'detect_line'): # put back as they were when finished
            self.CAMERA.set_line_detection_colour(colour)
            self.CAMERA.set_line_detection_options(lines=True, crossings=stop_at_crossing)
            self.point_camera(0, LOOK_DOWN, duration=0.3)
            time.sleep(SETTLE_TIME)

            endtime = self.run_clock() + timelimit
            last_seen = self.run_clock()
            blocked, clear_since = False, None

            while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
                line = self.CAMERA.wait_for_detection().get('detect_line', {}) # waits for the next camera frame
                now = self.run_clock()

                # Something in the way?
                if lidar is not None:
                    ahead = lidar.get_distance(0, OBSTACLE_CONE) # None if there is no recent scan
                    if ahead is None or ahead < stop_distance:
                        if not blocked:
                            data['obstacle_stops'] += 1
                            self.logger.info(f"{NAME}: waiting for the way ahead to clear")
                        blocked, clear_since = True, None
                    elif blocked:
                        clear_since = clear_since or now
                        blocked = now - clear_since < CLEAR_TIME
                    if blocked:
                        self.stop()
                        last_seen = now # waiting doesn't count as losing the line
                        continue

                # At a crossing?
                crossing = line.get('crossing')
                if (stop_at_crossing and crossing and time.time() - crossing.get('time', 0) < FRESH
                        and crossing['y'] >= CROSSING_LOW * FRAME_HEIGHT):
                    data['result'] = 'crossing'
                    break

                # Follow the line ('found' alone may only mean straight edges were seen somewhere)
                if 'angle' not in line:
                    self.stop()
                    if now - last_seen > LOST_TIME:
                        data['result'] = 'line lost'
                        break
                    continue
                data['found'], last_seen = True, now

                angle = line['angle'] # degrees, positive = the line goes off to the left
                turn = clamp(TURN_KP * math.radians(angle), -MAX_TURN, MAX_TURN)
                forward = speed * (1 - SLOW_DOWN * min(1.0, abs(angle) / SHARP_BEND))
                self.set_velocity(linear_x=forward, angular_z=turn)

            self.stop()
            if self.routine == NAME: # finished normally (not stopped): point the camera back where it was
                self.point_camera(*camera_before, duration=0.3)

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        if self.is_latest_run:
            line_detector.colour, line_detector.find_line, line_detector.find_crossing = settings_before
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}")
    data['endtime'] = time.time()
    return data
