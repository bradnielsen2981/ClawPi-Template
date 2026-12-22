# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.hand_control(...). `self` is the robot.
#
# Works the claw with hand signals shown to the camera, while the camera follows the hand. The wheels don't move.
#
#   Open palm     open the claw        (claw_from='gesture')
#   Fist          close the claw       (claw_from='gesture')
#   Pinch         thumb and index finger touching closes the claw, spreading them opens it, and in between is in
#                 between                                               (claw_from='pinch')
#   Thumbs up     raise the claw
#   Thumbs down   lower the claw
#   Victory (V)   finish
#
# A signal has to show in CONFIRM_FRAMES pictures in a row, so a hand changing shape doesn't set off the signals it
# passes through on the way. Only the nearest (biggest) hand counts.
#
# The hand model is big: turning it on can take a few seconds the first time, and it needs a lot of the Pi's CPU.
import time

from .routine_tools import clamp, routine_running, using_detectors

NAME = 'hand_control'
FRAME_WIDTH, FRAME_HEIGHT = 640, 480
FRESH = 0.5              # seconds: an older hand result counts as no hand (the model has stopped)
CONFIRM_FRAMES = 3       # pictures in a row that must show the same signal before it is obeyed
SERVO_TIME = 0.4         # seconds the claw takes for a move made by a signal

# Pinch: the claw follows the gap between thumb and index finger
PINCH_SMOOTHING = 0.5    # 0 = follow every reading, nearer 1 = smoother but slower
PINCH_STEP = 0.05        # the claw only moves for a change bigger than this (0-1), so it doesn't buzz
PINCH_PERIOD = 0.1       # seconds between claw moves
PINCH_SERVO_TIME = 0.1   # seconds each of those moves takes

# Following the hand with the camera (as face_tracking: move part of the way, then wait for a new picture)
TRACKING_GAIN = 0.05     # degrees moved per pixel the hand is off centre, each move
MAX_STEP = 8             # most degrees to move at once
DEAD_ZONE = 25           # pixels from the middle that count as centred
MOVE_TIME = 0.15         # seconds the camera servos take for each move
SETTLE_TIME = 0.15       # extra seconds after a move before a picture counts

SIGNALS = ['open_palm', 'fist', 'thumbs_up', 'thumbs_down', 'victory']


def hand_control(self, timelimit=120, track_camera=True, claw_from='gesture'):
    """
    Works the claw with hand signals: open palm opens it and a fist closes it (or the claw follows a pinch), thumbs
    up raises it and thumbs down lowers it. A V sign (victory) finishes. The camera follows the hand.

    Args:
        timelimit (int/float): Seconds to watch for signals. Defaults to 120.
        track_camera (bool): Turn the camera to keep the hand in the middle of the picture, and point it straight
                             ahead again when finished. Defaults to True.
        claw_from (str): 'gesture' opens and closes the claw with an open palm and a fist. 'pinch' makes the claw
                         copy the gap between the thumb and index finger. Defaults to 'gesture'.

    Returns:
        dict: 'result' says why it ended: 'time limit' or 'victory'. 'seen' is True if a hand was ever in view,
              'claw' and 'lift' are the last amounts sent (0 to 1, None if never), and 'signals' counts each signal.
    """
    if claw_from not in ('gesture', 'pinch'):
        raise ValueError("claw_from has to be 'gesture' or 'pinch'")
    if self.CAMERA.status != "Running":
        raise RuntimeError("the camera isn't running, so it can't see a hand")

    self.set_routine(NAME)
    data = {'routine': NAME, 'starttime': time.time(), 'result': 'time limit', 'seen': False,
            'claw': None, 'lift': None, 'signals': {signal: 0 for signal in SIGNALS}}
    hand_detector = self.CAMERA.detectors['detect_hand']
    gestures_before = list(hand_detector.watch_gestures)

    try:
        with using_detectors(self, 'detect_hand'): # put back as they were when finished
            self.CAMERA.set_hand_gestures(SIGNALS)
            endtime = self.run_clock() + timelimit
            candidate, frames, obeyed = None, 0, None # the signal seen lately, pictures in a row, the last one obeyed
            pinch, pinch_sent_at = None, 0
            look_after = 0 # only follow the hand in pictures taken after the camera has settled

            while routine_running(self, NAME, endtime): # handles Stop, Pause and the time limit
                result = self.CAMERA.wait_for_detection().get('detect_hand') or {} # waits for the next camera frame
                hand = None
                if result.get('found') and result.get('hands') and time.time() - result.get('time', 0) < FRESH:
                    hand = result['hands'][0] # the nearest; its gesture isn't sticky, unlike result['gestures']
                    data['seen'] = True
                if hand is None:
                    candidate, frames, obeyed, pinch = None, 0, None, None # a new hand starts afresh
                    continue

                # A signal, once it has been seen in enough pictures in a row
                gesture = hand.get('gesture')
                gesture = gesture if gesture in SIGNALS else None
                frames = frames + 1 if gesture == candidate else 1
                candidate = gesture
                if gesture and frames >= CONFIRM_FRAMES and gesture != obeyed:
                    obeyed = gesture
                    data['signals'][gesture] += 1
                    self.logger.info(f"{NAME}: {gesture}")
                    if gesture == 'victory':
                        data['result'] = 'victory'
                        break
                    if gesture == 'thumbs_up':
                        data['lift'] = 1.0
                        self.set_lift(1.0, duration=SERVO_TIME, wait=False)
                    elif gesture == 'thumbs_down':
                        data['lift'] = 0.0
                        self.set_lift(0.0, duration=SERVO_TIME, wait=False)
                    elif claw_from == 'gesture': # open_palm or fist
                        data['claw'] = 1.0 if gesture == 'open_palm' else 0.0
                        self.set_claw(data['claw'], duration=SERVO_TIME, wait=False)
                elif gesture is None and frames >= CONFIRM_FRAMES:
                    obeyed = None # the hand has been in no signal for a while: the same signal again counts again

                # Pinch: the claw copies the gap between thumb and index finger
                if claw_from == 'pinch' and hand.get('pinch') is not None:
                    reading = clamp(hand['pinch'], 0.0, 1.0)
                    pinch = reading if pinch is None else PINCH_SMOOTHING * pinch + (1 - PINCH_SMOOTHING) * reading
                    now = self.run_clock()
                    if now - pinch_sent_at >= PINCH_PERIOD and (data['claw'] is None or abs(pinch - data['claw']) > PINCH_STEP):
                        data['claw'], pinch_sent_at = round(pinch, 2), now
                        self.set_claw(data['claw'], duration=PINCH_SERVO_TIME, wait=False)

                # Follow the hand with the camera
                if track_camera and result['time'] > look_after:
                    x, y = hand['centre']
                    error_x = FRAME_WIDTH / 2 - x  # positive = hand is left of centre
                    error_y = FRAME_HEIGHT / 2 - y # positive = hand is above centre
                    pan_step = 0 if abs(error_x) < DEAD_ZONE else clamp(error_x * TRACKING_GAIN, -MAX_STEP, MAX_STEP)
                    tilt_step = 0 if abs(error_y) < DEAD_ZONE else clamp(error_y * TRACKING_GAIN, -MAX_STEP, MAX_STEP)
                    if pan_step or tilt_step:
                        self.point_camera(self.camera_pan + pan_step, self.camera_tilt + tilt_step, duration=MOVE_TIME)
                        look_after = time.time() + MOVE_TIME + SETTLE_TIME

            if track_camera and self.routine == NAME: # finished normally (not stopped)
                self.centre_camera_view()

    except Exception as e:
        self.emergency_shutdown(f"{NAME} crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed. The claw stays where it is.
        if self.is_latest_run:
            hand_detector.watch_gestures = gestures_before
        self.stop_routine()

    self.logger.info(f"{NAME} ended: {data['result']}, signals {data['signals']}")
    data['endtime'] = time.time()
    return data
