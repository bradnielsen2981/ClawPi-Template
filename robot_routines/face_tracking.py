# -*- coding: utf-8 -*-
# A robot routine, called as ROBOT.face_tracking(...). `self` is the robot.
import time

from .routine_tools import pause_for_behaviour

# How the tracking works: look at a fresh picture, move the camera part of the way toward the face, then WAIT
# until the camera has stopped and a new picture has been taken before looking again. Moving on every frame
# overshoots, because each picture arrives a little after the camera has started moving and would add another step.
#
# How strongly the camera turns toward the face: degrees moved per pixel the face is off centre, each move.
# About 0.1 degrees per pixel would centre the face in one move (640 pixel picture, ~65 degree view), so 0.05
# moves about half way: slower, but it doesn't overshoot. Bigger = faster but can wobble.
TRACKING_GAIN = 0.05
MAX_STEP = 8          # Most degrees to move at once, so a wrong detection can't swing the camera far
DEAD_ZONE = 25        # Pixels from centre that count as centred (stops the camera jittering)
MOVE_TIME = 0.15      # Seconds the servos take for each move (smoother than jumping straight there)
SETTLE_TIME = 0.15    # Extra seconds after a move before a picture counts (the camera picture lags behind)

def face_tracking(self, timelimit=30, recentre=True):
    """
    Moves the camera (pan and tilt) to keep the largest face in the middle of the picture.
    The robot's wheels don't move. If the face is lost, the camera stays where it is until one is seen again.
    Face detection is turned on while it runs. Turning face detection off (e.g. the dashboard's Detect Face
    button) stops the tracking.

    Args:
        timelimit (int/float): Seconds to track for before stopping. Defaults to 30.
        recentre (bool): Point the camera straight ahead again when finished. Defaults to True.

    Returns:
        dict: The final detection data snapshot and timestamp.
    """
    self.set_routine("face_tracking")
    data = {'routine': "face_tracking", 'starttime': time.time()}
    face_was_on = "detect_face" in self.CAMERA.get_detectors() # left on when finished if it was already on
    face_turned_off = False # set if someone turns face detection off while tracking

    try:
        self.CAMERA.add_detector("detect_face")
        endtime = time.time() + timelimit
        look_after = 0 # only use face detections made after this time (after the last move has settled)

        while time.time() < endtime:
            if self.routine != "face_tracking": # interrupted by a behaviour, or stopped
                paused = pause_for_behaviour(self, "face_tracking")
                if paused is None:
                    break # stopped, so end the routine
                endtime += paused # the pause doesn't count toward the time limit
                continue
            if "detect_face" not in self.CAMERA.get_detectors(): # face detection was turned off: stop tracking
                self.logger.info("Face detection turned off: face tracking stopped")
                face_turned_off = True
                break

            data.update(self.CAMERA.wait_for_detection()) # waits for the next camera frame
            face_data = data.get('detect_face', {})
            if not face_data.get('found'):
                continue
            # The detector keeps showing the last face for a short time after losing it. Only act on a face seen
            # in a new picture taken after the camera stopped moving, or the camera keeps chasing an old position.
            if face_data['time'] <= look_after:
                continue

            x, y = face_data['largest']['center']
            width, height = face_data['frame_size']
            error_x = width / 2 - x  # positive = face is left of centre
            error_y = height / 2 - y # positive = face is above centre

            # Positive pan turns the camera left and positive tilt turns it up, toward the face
            pan_step = 0 if abs(error_x) < DEAD_ZONE else max(-MAX_STEP, min(MAX_STEP, error_x * TRACKING_GAIN))
            tilt_step = 0 if abs(error_y) < DEAD_ZONE else max(-MAX_STEP, min(MAX_STEP, error_y * TRACKING_GAIN))
            if pan_step or tilt_step:
                self.point_camera(self.camera_pan + pan_step, self.camera_tilt + tilt_step, duration=MOVE_TIME)
                look_after = time.time() + MOVE_TIME + SETTLE_TIME

        if recentre and self.routine == "face_tracking" and not face_turned_off: # finished normally (not stopped)
            self.centre_camera_view()

    except Exception as e:
        self.emergency_shutdown(f"face_tracking crashed: {e}")
        raise
    finally:
        # Always runs - finished, stopped or crashed. Face detection goes off again unless it was on before
        # (other detectors are left as they are, including any turned on while tracking).
        if not face_was_on or face_turned_off:
            self.CAMERA.remove_detector("detect_face")
        self.stop_routine()

    data['endtime'] = time.time()
    return data
