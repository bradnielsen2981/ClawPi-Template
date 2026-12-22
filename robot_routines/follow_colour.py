# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.follow_colour(...). `self` is the robot.
#
# Follows something of one colour (a red ball, say) with the camera: turns the wheels to keep it in the middle of the
# picture, and drives forward or back to keep it the same size in the picture, which keeps the same distance from it.
# If it is lost, the robot stops, and after a while turns slowly to look for it on the side it was last seen.
#
# It goes by size alone, so it stays further from a small ball than a big one: set keep_area for the thing followed.
# It can't see anything except that colour, so switch on the avoid_obstacles behaviour as well.
import math, time

from .routine_tools import PID, clamp, routine_running, using_detectors

NAME = 'follow_colour'
FRAME_WIDTH, FRAME_HEIGHT = 640, 480
FRESH = 0.5              # seconds: an older detection counts as lost (the camera has stopped)

# Turning to keep it in the middle (Hiwonder's object_tracking: pid_yaw 0.006, dead zone 20 pixels)
TURN_KP = 0.006          # turn speed (radians per second) for each pixel it is off centre
MAX_TURN = 1.2           # radians per second
CENTRED = 20             # pixels from the middle that count as centred
FACING = 200             # pixels: further off centre than this it only turns, without driving forward

# Keeping the distance. The square root of the area goes down evenly as the thing moves away, so it is used instead
# of the area itself: the error is how much too small (positive, drive forward) or too big (negative, back away).
DRIVE_KP = 1.5           # speed (m/s) for each unit of error in the square root of the fraction of the picture
CLOSE_ENOUGH = 0.1       # it doesn't drive while the size is within this fraction of keep_area's size
BOTTOM_EDGE = 5          # pixels: a blob touching the bottom of the picture is cut off, so it is nearer than it looks
ROOM_BEHIND = 30         # cm that have to be free behind before it backs away (checked when the lidar is running)

# Searching when it is lost
SEARCH_AFTER = 2.0       # seconds after losing it before turning to look for it
SEARCH_TURN = 0.4        # radians per second

# Tilting the camera to keep it in view (as in face_tracking: move, then wait for a new picture before moving again)
TILT_GAIN = 0.05         # degrees moved per pixel it is off centre, each move
MAX_TILT_STEP = 8        # most degrees to tilt at once
TILT_DEAD_ZONE = 40      # pixels above or below the middle that need no tilt
MOVE_TIME = 0.15         # seconds the servo takes for each move
SETTLE_TIME = 0.15       # extra seconds after a move before a picture counts


def follow_colour(self, colour='red', timelimit=60, keep_area=0.08, use_camera=True, max_speed=0.2):
    """
    Follows something of one colour, keeping it in front and at the same distance.

    Args:
        colour (str): The colour name from the colour calibration to follow. Defaults to 'red'.
        timelimit (int/float): Seconds to follow for. Defaults to 60.
        keep_area (float): How much of the picture it should fill, from 0.005 to 0.5. Bigger keeps the robot
                           closer. Defaults to 0.08 (a 7 cm ball about 20 cm from the camera).
        use_camera (bool): Also tilt the camera up and down to keep it in view. The camera points straight ahead
                           again when finished. Defaults to True.
        max_speed (float): Fastest it drives, in m/s. Defaults to 0.2.

    Returns:
        dict: 'result' says why it ended ('time limit'), 'found' is True if it was ever seen, and 'detect_colour' is
              the last colour detection.
    """
    if not 0.005 <= keep_area <= 0.5:
        raise ValueError("keep_area has to be from 0.005 to 0.5")
    if max_speed <= 0:
        raise ValueError("max_speed has to be more than 0")
    known = getattr(self.CAMERA, 'lab_colours', None)
    if known is not None and colour not in known:
        raise ValueError(f"'{colour}' isn't a calibrated colour: use one of {', '.join(sorted(known))}")
    if self.CAMERA.status != "Running":
        raise RuntimeError("the camera isn't running, so there is nothing to follow")

    lidar = self.LIDAR # got before moving: the first time, the lidar can take a few seconds to start

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'found': False}
    keep_size = math.sqrt(keep_area)

    try:
        self.set_led_colour(colour)
        with using_detectors(self, 'detect_colour'): # put back as they were when finished
            self.CAMERA.set_detection_colours([colour]) # just this colour, so the camera keeps up
            turning = PID(kp=TURN_KP, limit=MAX_TURN)
            driving = PID(kp=DRIVE_KP, limit=max_speed)
            endtime = self.run_clock() + timelimit
            last_seen = self.run_clock()
            last_side = 1        # 1 = it was last seen on the left, -1 = on the right
            look_after = 0       # only tilt the camera on pictures taken after this (after the last tilt settled)

            while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
                detections = self.CAMERA.wait_for_detection() # waits for the next camera frame
                now = self.run_clock()
                blob = detections.get('detect_colour', {}).get(colour, {})
                if not blob.get('found') or time.time() - blob.get('time', 0) > FRESH:
                    turning.reset()
                    driving.reset()
                    if now - last_seen < SEARCH_AFTER:
                        self.stop() # it may come back into view
                    else:
                        self.set_velocity(angular_z=SEARCH_TURN * last_side) # look for it where it went
                    continue
                data['found'], data['detect_colour'] = True, blob
                last_seen = now

                (x, y), (width, height), _ = blob['rect']
                off_centre = FRAME_WIDTH / 2 - x  # positive = left of the middle
                if off_centre:
                    last_side = 1 if off_centre > 0 else -1

                # Turn to keep it in the middle (positive angular_z = turn left)
                turn = turning.update(off_centre, now) if abs(off_centre) > CENTRED else 0

                # Drive to keep its size: forward if it looks too small, back if too big
                too_small = keep_size - math.sqrt(blob['area'] / (FRAME_WIDTH * FRAME_HEIGHT))
                forward = driving.update(too_small, now) if abs(too_small) > CLOSE_ENOUGH * keep_size else 0
                if forward > 0 and (abs(off_centre) > FACING or y + height / 2 >= FRAME_HEIGHT - BOTTOM_EDGE):
                    forward = 0 # turn to face it first; or it is cut off at the bottom, so nearer than it looks
                if forward < 0 and not room_behind(lidar):
                    forward = 0

                self.set_velocity(linear_x=forward, angular_z=turn)

                # Tilt the camera toward it, on pictures taken since the last tilt settled
                if use_camera and blob['time'] > look_after:
                    above = FRAME_HEIGHT / 2 - y # positive = above the middle
                    if abs(above) > TILT_DEAD_ZONE:
                        step = clamp(above * TILT_GAIN, -MAX_TILT_STEP, MAX_TILT_STEP)
                        self.point_camera(self.camera_pan, self.camera_tilt + step, duration=MOVE_TIME)
                        look_after = time.time() + MOVE_TIME + SETTLE_TIME

            self.stop()
            if use_camera and self.routine == NAME: # finished normally (not stopped)
                self.centre_camera_view()

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        if self.is_latest_run and not self.is_shutdown:
            self.set_led_colour() # LEDs off
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}")
    data['endtime'] = time.time()
    return data


def room_behind(lidar):
    """True if the lidar shows room to back away, or if the lidar isn't running (then it can't tell)."""
    return lidar.status != "Running" or lidar.is_clear(ROOM_BEHIND / 100, 180, 60)
