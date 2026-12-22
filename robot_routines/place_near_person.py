# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.place_near_person(...). `self` is the robot.
#
# Takes what the claw is holding to a person and lets go of it:
#
#   1. Find someone:  tilts the camera up and turns on the spot until it sees a face, then turns to face them.
#   2. Go to them:    drives toward them, still steering on the face while it is in view, until the lidar reads
#                     distance ahead (their legs).
#   3. Let go:        release='put_down' lowers the claw, opens it and lifts it clear. release='palm' holds the
#                     claw out and opens it when the person holds an open palm up close to the camera (it puts the
#                     block down if nobody does within palm_wait seconds).
#   4. Back away a little.
#
# Usually run after pick_up_colour (the deliver_colour goal behaviour does both). The numbers come from Hiwonder's
# demo for this robot (example/color_track_pick): camera tilt servo at 1800 to look for faces, turning at 0.45 rad/s,
# lined up within 10 pixels of their 320, driving at 0.1 m/s and backing off 5 cm after letting go.
import time

from .routine_tools import clamp, routine_running, using_detectors

NAME = 'place_near_person'
FRESH = 0.5              # seconds: an older detection counts as nothing seen
FOUND_FRAMES = 3         # pictures in a row with a face, before it counts as found

LOOK_UP = 27             # degrees of camera tilt to see faces (Hiwonder: tilt servo at 1800)
SETTLE_TIME = 0.4        # seconds for the camera to move and a new picture to arrive
SEARCH_TURN = 0.45       # radians per second, turning to look for someone
TURN_KP, MAX_TURN = 0.005, 0.5   # turn speed per pixel the face is off centre (Hiwonder: 0.010 per pixel of 320)
LINED_UP = 20            # pixels from the middle that count as facing them
SPEED = 0.10             # m/s toward them
LIDAR_CONE = 30          # degrees wide, the area ahead checked for the person
DRIVE_TIME = 30          # most seconds to drive toward them before giving up on that try

PALM_NEAR = 0.15         # an open palm this big (fraction of the picture height) is close to the claw
PALM_HOLD = 0.5          # seconds the palm has to be held there
OPEN_TIME = 0.5          # seconds for the claw to open
BACK_OFF_TIME = 0.5      # seconds backing away at SPEED (5 cm)


def place_near_person(self, timelimit=60, distance=0.4, release='put_down', palm_wait=15):
    """
    Finds someone with the camera, drives up to them and lets go of what the claw is holding.

    Args:
        timelimit (int/float): Seconds to keep trying to find and reach someone. Defaults to 60.
        distance (float): How close to drive, in metres from the lidar (the middle of the robot) to their legs.
                          Defaults to 0.4.
        release (str): 'put_down' puts it on the floor in front of them. 'palm' holds it out and lets go when they
                       hold an open palm up close to the camera. Defaults to 'put_down'.
        palm_wait (int/float): With release='palm', seconds to wait for a palm before putting it down instead.
                               Defaults to 15.

    Returns:
        dict: 'result' says how it ended: 'placed' (put on the floor), 'handed over' (let go into a hand) or
              'time limit' (nobody found or reached). 'found' is True if a face was ever seen.
    """
    if release not in ('put_down', 'palm'):
        raise ValueError("release has to be 'put_down' or 'palm'")
    if not 0.2 <= distance <= 2.0:
        raise ValueError("distance has to be from 0.2 to 2.0 metres")
    if self.CAMERA.status != "Running":
        raise RuntimeError("the camera isn't running, so it can't find anyone")
    lidar = self.LIDAR # the first time, the lidar can take a few seconds to start
    if lidar.status != "Running":
        raise RuntimeError("the lidar isn't running, so it can't tell how close the person is")

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'found': False}
    endtime = None

    def running():
        return routine_running(self, NAME, endtime)

    def face():
        """The largest face's x offset from the middle (pixels, positive = left), or None."""
        found = self.CAMERA.wait_for_detection().get('detect_face', {})
        if not found.get('found') or not found.get('largest') or time.time() - found.get('time', 0) > FRESH:
            return None
        width = found.get('frame_size', (640, 480))[0]
        return width / 2 - found['largest']['center'][0]

    def settle(seconds=SETTLE_TIME):
        """Waits for the servos, still answering Stop and Pause."""
        until = self.run_clock() + seconds
        while running() and self.run_clock() < until:
            time.sleep(0.02)

    def find_and_face():
        """Turns until a face has been seen for a few pictures, then turns to face it. True when facing someone."""
        frames = 0
        while running():
            off = face()
            if off is None:
                frames = 0
                self.set_velocity(angular_z=SEARCH_TURN)
                continue
            data['found'] = True
            frames += 1
            if frames < FOUND_FRAMES:
                self.stop()
            elif abs(off) <= LINED_UP:
                self.stop()
                return True
            else:
                self.set_velocity(angular_z=clamp(TURN_KP * off, -MAX_TURN, MAX_TURN))
        return False

    def drive_up():
        """Drives toward them until the lidar reads distance ahead. True when there."""
        started = self.run_clock()
        while running() and self.run_clock() - started < DRIVE_TIME:
            ahead = lidar.get_distance(0, LIDAR_CONE) # None if there is no recent scan
            if ahead is None:
                self.stop() # driving blind
                time.sleep(0.05)
                continue
            if ahead <= distance:
                self.stop()
                return True
            off = face()
            turn = 0 if off is None or abs(off) <= LINED_UP else clamp(TURN_KP * off, -MAX_TURN, MAX_TURN)
            self.set_velocity(linear_x=SPEED, angular_z=turn)
        self.stop()
        return False

    def wait_for_palm():
        """True once an open palm has been held close to the camera for PALM_HOLD, False after palm_wait."""
        until, since = self.run_clock() + palm_wait, None
        while running() and self.run_clock() < until:
            hands = self.CAMERA.wait_for_detection().get('detect_hand', {})
            fresh = time.time() - hands.get('time', 0) <= FRESH
            near = fresh and any(h.get('gesture') == 'open_palm' and h.get('size', 0) >= PALM_NEAR
                                 for h in hands.get('hands') or [])
            now = self.run_clock()
            since = (since if since is not None else now) if near else None
            if since is not None and now - since >= PALM_HOLD:
                return True
        return False

    try:
        with using_detectors(self, 'detect_face'): # put back as they were when finished
            endtime = self.run_clock() + timelimit
            self.point_camera(0, LOOK_UP, duration=0.3)
            settle()
            while running():
                if find_and_face() and drive_up():
                    break

            if running():
                self.centre_camera_view() # looking ahead, at the claw and a hand held out to it
                handed = False
                if release == 'palm':
                    hand_detector = self.CAMERA.detectors['detect_hand']
                    gestures_before = list(hand_detector.watch_gestures)
                    try:
                        with using_detectors(self, 'detect_hand'):
                            self.CAMERA.set_hand_gestures(gestures_before + ['open_palm'])
                            self.logger.info(f"{NAME}: waiting up to {palm_wait} s for an open palm")
                            handed = wait_for_palm()
                    finally:
                        if self.is_latest_run:
                            hand_detector.watch_gestures = gestures_before
                if handed:
                    self.set_claw(1.0, duration=OPEN_TIME, wait=False)
                    settle(OPEN_TIME)
                    data['result'] = 'handed over'
                elif running():
                    self.put_down()
                    data['result'] = 'placed'
                if running():
                    self.set_velocity(linear_x=-SPEED)
                    settle(BACK_OFF_TIME)
            self.stop()
            if self.routine == NAME: # finished normally (not stopped)
                self.centre_camera_view()

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}")
    data['endtime'] = time.time()
    return data
