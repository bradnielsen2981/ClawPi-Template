# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.pose_control(...). `self` is the robot.
#
# Drives the robot with arm signals from someone standing in front of the camera, about 2 m away so their whole upper
# body is in the picture:
#
#   Left arm up   (the person's own left)   slide to the person's left, which is the robot's right
#   Right arm up                            slide to the person's right, the robot's left
#   Both arms up                            forward, toward the person
#   Arms out sideways                       back, away from the person
#   Anything else, or nobody in view        stop
#
# Each signal moves the robot for MOVE_TIME seconds, and holding it keeps it moving. So when the arm comes down, or
# the person walks out of view, the robot stops within MOVE_TIME. When the lidar is running, it also won't move
# toward anything closer than STOP_DISTANCE, including the person.
#
# The pose model is big: turning it on can take a few seconds the first time, and it needs a lot of the Pi's CPU.
import time

from .routine_tools import routine_running, using_detectors

NAME = 'pose_control'
MOVE_TIME = 0.5          # seconds each signal moves the robot for
CONFIRM_FRAMES = 2       # pictures in a row that must show the same signal before it moves (one odd one doesn't)
FRESH = 0.5              # seconds: an older pose result counts as nobody seen (the model has stopped)
STOP_DISTANCE = 0.35     # metres from the lidar (the middle of the robot) that have to be free in the direction it moves
CONE = 60                # degrees wide, the area checked in that direction

# Signal -> (forward, left) direction, and the lidar direction it moves toward (degrees, 0 = ahead, 90 = left)
MOVES = {
    'both_arms_up': ((1, 0), 0),       # checked first: both arms up also shows as left_arm_up and right_arm_up
    'arms_out': ((-1, 0), 180),
    'left_arm_up': ((0, -1), -90),     # the person's left is the robot's right
    'right_arm_up': ((0, 1), 90),
}


def pose_control(self, timelimit=120, speed=0.2):
    """
    Drives the robot with arm signals: left or right arm up slides to that side (the person's side), both arms up
    comes forward, arms out sideways goes back. Anything else stops it.

    Args:
        timelimit (int/float): Seconds to keep watching for signals. Defaults to 120.
        speed (float): Speed of each move, in m/s. Defaults to 0.2 (Hiwonder's version uses 0.3).

    Returns:
        dict: 'result' says why it ended ('time limit'), 'moves' counts how many times each signal was obeyed, and
              'seen' is True if a person was ever in view.
    """
    if speed <= 0:
        raise ValueError("speed has to be more than 0")
    if self.CAMERA.status != "Running":
        raise RuntimeError("the camera isn't running, so it can't see anyone")
    lidar = self.LIDAR # got before moving: the first time, the lidar can take a few seconds to start

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'seen': False,
            'moves': {signal: 0 for signal in MOVES}}
    pose_detector = self.CAMERA.detectors['detect_pose']
    gestures_before = list(pose_detector.watch_gestures)

    try:
        with using_detectors(self, 'detect_pose'): # put back as they were when finished
            self.CAMERA.set_pose_gestures(list(MOVES))
            endtime = self.run_clock() + timelimit
            moving, move_until = None, 0     # the signal being obeyed, and until when
            candidate, frames = None, 0      # the signal seen lately, and in how many pictures in a row

            while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
                pose = self.CAMERA.wait_for_detection().get('detect_pose') or {} # waits for the next camera frame
                now = self.run_clock()

                signal = None
                if pose.get('found') and pose.get('people') and time.time() - pose.get('time', 0) < FRESH:
                    data['seen'] = True
                    gestures = pose['people'][0]['gestures'] # the nearest person's, not the sticky ones
                    signal = next((s for s in MOVES if s in gestures), None)
                frames = frames + 1 if signal == candidate else 1
                candidate = signal

                if signal and frames >= CONFIRM_FRAMES:
                    if signal != moving:
                        data['moves'][signal] += 1
                        self.logger.info(f"{NAME}: {signal}")
                    moving, move_until = signal, now + MOVE_TIME
                if moving and now >= move_until:
                    moving = None

                if moving:
                    (forward, left), towards = MOVES[moving]
                    if lidar.status != "Running" or lidar.is_clear(STOP_DISTANCE, towards, CONE):
                        self.set_velocity(linear_x=forward * speed, linear_y=left * speed)
                        continue
                self.stop()

            self.stop()

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed
        if self.is_latest_run:
            pose_detector.watch_gestures = gestures_before
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}, moves {data['moves']}")
    data['endtime'] = time.time()
    return data
