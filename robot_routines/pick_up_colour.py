# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.pick_up_colour(...). `self` is the robot.
#
# Finds a small block of one colour on the floor, drives up to it and picks it up with the claw:
#
#   1. Search:   sweeps the camera from side to side. If the block isn't in sight, it turns the robot and sweeps again.
#   2. Face it:  turns the robot toward the block and points the camera straight ahead again.
#   3. Approach: with the claw lowered and open, it turns until the block lines up with the claw, then drives forward
#                until the block is low enough in the picture to be between the claw's jaws. It never turns and
#                drives at the same time, because the block would slip out of view.
#   4. Grab:     closes the claw and lifts it.
#   5. Check:    if the block is still on the floor in front of the claw, it missed: it backs off and tries again.
#
# The positions come from Hiwonder's own colour pick-up demo for this robot (example/color_track_pick), converted from
# their 320x120 picture to the app's 640x480 one. They are only a starting point: check them on the robot (Phase 0.7),
# especially PICK_Y and AIM_X, with a 3 cm block. Switch avoid_obstacles off while it runs: it drives right up to
# the block, which avoid_obstacles would see as an obstacle.
import math, time

from clawpiinterface import CLAW_CLOSED, CLAW_OPEN, CLAW_LIFT_DOWN, CLAW_LIFT_UP
from .routine_tools import clamp, routine_running, using_detectors

NAME = 'pick_up_colour'
FRAME_WIDTH, FRAME_HEIGHT = 640, 480
DEGREES_PER_PIXEL = 65 / FRAME_WIDTH   # the camera sees about 65 degrees across
FRESH = 0.5              # seconds: an older detection counts as lost

# Camera and claw (Hiwonder: camera tilt servo at 1300, gripper closed on a block at 1700, arm lifted to 1700)
CAMERA_TILT = -18        # degrees
GRIP_BLOCK = (1700 - CLAW_CLOSED) / (CLAW_OPEN - CLAW_CLOSED)            # set_claw amount that holds a 3 cm block
LIFT_HOLD = (1700 - CLAW_LIFT_DOWN) / (CLAW_LIFT_UP - CLAW_LIFT_DOWN)    # set_lift amount for carrying it
SERVO_TIME = 0.4         # seconds for the claw to lower and open
GRIP_TIME = 0.45         # seconds for the claw to close
LIFT_TIME = 0.65         # seconds for the claw to lift

# Searching (Hiwonder sweeps 1.8 degrees every 0.05 s)
SWEEP_LIMIT = 60         # degrees either side
SWEEP_STEP = 1.8         # degrees
SWEEP_PERIOD = 0.05      # seconds
FOUND_FRAMES = 3         # pictures in a row with the block in, before it counts as found
SEARCH_TURN = 120        # degrees the robot turns when a sweep finds nothing
SETTLE_TIME = 0.4        # seconds for the camera to move and a new picture to arrive

# Approaching (Hiwonder: turn 0.012 per pixel of 320, at most 0.55; drive 0.003 per pixel of 120, 0.04 to 0.18 m/s)
AIM_X = 360              # pixels: where the block lines up with the claw (right of the middle, like the claw)
AIM_TOLERANCE = 56       # pixels either side of AIM_X that count as lined up
PICK_Y = 365             # pixels down the picture: the block is between the claw's jaws
TURN_KP, MAX_TURN = 0.006, 0.55
DRIVE_KP, MIN_SPEED, MAX_SPEED = 0.00075, 0.04, 0.18
LOST_TIME = 2.0          # seconds without seeing the block before searching again
APPROACH_TIME = 8.0      # seconds an approach may take before starting again from the search

# After a miss
BACK_OFF_TIME, BACK_OFF_SPEED = 1.0, 0.1   # seconds, m/s
MISSED_BELOW = PICK_Y - 60                 # the block still this low in the picture is still on the floor


def pick_up_colour(self, colour='red', timelimit=90, attempts=2):
    """
    Finds a block of one colour on the floor, drives up to it and picks it up with the claw.

    Args:
        colour (str): The colour name from the colour calibration. Defaults to 'red'.
        timelimit (int/float): Seconds to keep trying for. Defaults to 90.
        attempts (int): Grabs to try before giving up. Defaults to 2 (one retry).

    Returns:
        dict: 'result' says how it ended: 'picked', 'missed' (every grab missed) or 'time limit'. 'attempts' is how
              many grabs it made, and 'holding' is True if it thinks it has the block.
    """
    if attempts < 1:
        raise ValueError("attempts has to be at least 1")
    known = getattr(self.CAMERA, 'lab_colours', None)
    if known is not None and colour not in known:
        raise ValueError(f"'{colour}' isn't a calibrated colour: use one of {', '.join(sorted(known))}")
    if self.CAMERA.status != "Running":
        raise RuntimeError("the camera isn't running, so it can't find the block")

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'attempts': 0, 'holding': False}
    endtime = None

    def running():
        return routine_running(self, NAME, endtime)

    def block():
        """The block's (x, y, area) in the newest picture, or None."""
        found = self.CAMERA.wait_for_detection().get('detect_colour', {}).get(colour, {})
        if not found.get('found') or time.time() - found.get('time', 0) > FRESH:
            return None
        (x, y), _, _ = found['rect']
        return x, y, found['area']

    def settle(seconds=SETTLE_TIME):
        """Waits for the servos, still answering Stop and Pause."""
        until = self.run_clock() + seconds
        while running() and self.run_clock() < until:
            time.sleep(0.02)

    def search():
        """Sweeps the camera, turning the robot between sweeps. Returns the block's direction in degrees (positive =
        left of straight ahead), or None when out of time."""
        while running():
            pan = -SWEEP_LIMIT
            self.point_camera(pan, CAMERA_TILT, duration=0.5)
            settle(0.6)
            frames = 0
            while running() and pan <= SWEEP_LIMIT:
                seen = block()
                frames = frames + 1 if seen else 0
                if frames >= FOUND_FRAMES:
                    return self.camera_pan + (FRAME_WIDTH / 2 - seen[0]) * DEGREES_PER_PIXEL
                if not seen: # hold still while it might be the block, so the camera doesn't sweep past it
                    pan += SWEEP_STEP
                    self.point_camera(pan, CAMERA_TILT, duration=SWEEP_PERIOD)
            if running():
                self.logger.info(f"{NAME}: no {colour} block in sight, turning {SEARCH_TURN} degrees")
                self.point_camera(0, CAMERA_TILT, duration=0.3)
                self.turn_by(SEARCH_TURN)
        return None

    def approach():
        """Lines the block up with the claw and drives to it. True when it is between the jaws."""
        started = last_seen = self.run_clock()
        while running():
            seen = block()
            now = self.run_clock()
            if now - started > APPROACH_TIME:
                self.logger.info(f"{NAME}: the approach took too long, searching again")
                break
            if seen is None:
                self.stop()
                if now - last_seen > LOST_TIME:
                    break
                continue
            last_seen = now
            x, y, _ = seen
            off = AIM_X - x # positive = the block is left of where the claw is
            if abs(off) > AIM_TOLERANCE:
                self.set_velocity(angular_z=clamp(TURN_KP * off, -MAX_TURN, MAX_TURN))
            elif y >= PICK_Y:
                self.stop()
                return True
            else:
                self.set_velocity(linear_x=clamp(DRIVE_KP * (PICK_Y - y), MIN_SPEED, MAX_SPEED))
        self.stop()
        return False

    def ready_claw():
        self.set_lift(0.0, duration=SERVO_TIME, wait=False)
        self.set_claw(1.0, duration=SERVO_TIME, wait=False)

    try:
        self.set_led_colour(colour)
        with using_detectors(self, 'detect_colour'): # put back as they were when finished
            self.CAMERA.set_detection_colours([colour]) # just this colour, so the camera keeps up
            endtime = self.run_clock() + timelimit
            ready_claw()

            while running() and data['attempts'] < attempts:
                direction = search()
                if direction is None:
                    break
                self.logger.info(f"{NAME}: {colour} block {direction:.0f} degrees {'left' if direction > 0 else 'right'}")
                self.point_camera(0, CAMERA_TILT, duration=0.3)
                if abs(direction) > AIM_TOLERANCE * DEGREES_PER_PIXEL:
                    self.turn_by(direction)
                settle()
                if not running() or not approach():
                    continue

                # Grab
                data['attempts'] += 1
                self.set_claw(GRIP_BLOCK, duration=GRIP_TIME, wait=False)
                settle(GRIP_TIME)
                self.set_lift(LIFT_HOLD, duration=LIFT_TIME, wait=False)
                settle(LIFT_TIME + SETTLE_TIME)
                if not running():
                    break

                # Check: a block still low in the picture is still on the floor
                seen = next((b for b in (block(), block()) if b), None)
                if seen is None or seen[1] < MISSED_BELOW:
                    data['result'], data['holding'] = 'picked', True
                    self.logger.info(f"{NAME}: picked up the {colour} block (attempt {data['attempts']})")
                    break
                self.logger.info(f"{NAME}: missed the {colour} block (attempt {data['attempts']})")
                data['result'] = 'missed'
                ready_claw()
                self.set_velocity(linear_x=-BACK_OFF_SPEED)
                settle(BACK_OFF_TIME)
                self.stop()

            self.stop()
            if not data['holding']:
                data['result'] = 'missed' if data['attempts'] >= attempts else 'time limit'
            if self.routine == NAME: # finished normally (not stopped)
                if not data['holding']:
                    self.set_lift(LIFT_HOLD, duration=SERVO_TIME, wait=False) # don't leave the claw on the floor
                self.centre_camera_view()

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        if self.is_latest_run and not self.is_shutdown:
            self.set_led_colour() # LEDs off
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']} after {data['attempts']} attempt(s)")
    data['endtime'] = time.time()
    return data
