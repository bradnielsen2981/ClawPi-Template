# The camera, used by both pages: the video stream, the detection buttons and their Detection Data dropdown, the camera
# header buttons (centre, save picture) and the Picture and Frame Rate card's exposure settings.

import os
import cv2
from flask import Blueprint, request, jsonify, Response, current_app
from routes.shared import get_robot, admin_only, CONFIG
from interfaces import labcolourinterface as LAB

bp = Blueprint('camera', __name__)


# VIDEO STREAM (do not touch this!!)------------------------------------------------------
# Continually gets the frame from the camera
def videostream(camera):
    """Video streaming generator function. Ends the stream when the camera stops."""
    # camera is kept locally so Shutdown forgetting the robot can't crash the stream
    while camera.status == "Running":
        frame = camera.get_jpeg_frame() #can change quality to test efficiency
        if not frame:
            break
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')

# Embeds the videofeed by returning a continual stream as above
@bp.route('/videofeed')
def videofeed():
    """Video streaming route. Put this in the src attribute of an img tag."""
    robot = get_robot()
    if not robot:
        return '', 204
    response = Response(videostream(robot.CAMERA), mimetype='multipart/x-mixed-replace; boundary=frame')
    response.headers['Cache-Control'] = 'no-store' # a live stream: never keep a copy
    return response


# COLOUR MASK (the Colour mask button, shown while colour detection is on)---------------------
# One picture per request, drawn over the camera picture by the page (static/js/robot_common.js). Not a stream:
# switching between the mask and the picture then never opens new connections, which used to freeze the camera
# view (browsers allow only about 6 open connections to one server, and each video stream holds one).
@bp.route('/colourmaskpicture')
def colourmaskpicture():
    """A JPEG of what the colour detector sees: white where any colour it is looking for is found.
    It reads the colours and their ranges every time, so changing them shows on the next picture. 204 if none."""
    robot = get_robot()
    if not robot:
        return '', 204
    camera = robot.CAMERA
    frame = camera.get_rgb_frame()
    if frame is None:
        return '', 204
    ranges = [camera.lab_colours[c] for c in camera.get_detection_colours() if c in camera.lab_colours]
    ok, jpeg = cv2.imencode('.jpg', LAB.combined_mask_picture(frame, ranges), [int(cv2.IMWRITE_JPEG_QUALITY), 70])
    if not ok:
        return '', 204
    response = Response(jpeg.tobytes(), mimetype='image/jpeg')
    response.headers['Cache-Control'] = 'no-store'
    return response


# CAMERA HEADER BUTTONS-------------------------------------------------------------------
# Point the camera straight ahead (pan and tilt are hold-down buttons, see /hold in routes/dashboard.py)
@bp.route('/camera_centre', methods=['POST'])
def camera_centre():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    pan, tilt = robot.centre_camera_view()
    return jsonify({'message':'camera centred', 'pan':pan, 'tilt':tilt})

# Save the camera picture (as shown, with detections drawn) in static/photos. Replies with its web address.
@bp.route('/save_photo', methods=['POST'])
def save_photo():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    path = robot.CAMERA.save_frame_as_image()
    if not path:
        return jsonify({'message':'no picture to save'})
    current_app.logger.info(f'photo saved: {path}')
    return jsonify({'message':'saved', 'url':'/static/photos/' + os.path.basename(path)})


# DETECTION-------------------------------------------------------------------------------
# Models the Detect Object menu can load (see interfaces/camera_detectors/detect_object.py)
OBJECT_MODELS = ['yolo26n', 'best_traffic_26', 'best_garbage_26', 'best_FourLineFollowing']

# The Detect People menu runs one of these MediaPipe detectors at a time (pose and hand are heavy)
PEOPLE_DETECTORS = {'pose':'detect_pose', 'face':'detect_face', 'hand':'detect_hand', 'expression':'detect_expression'}

# Turn one detector on or off. Form fields:
#   detector - colour, line, object or people
#   on       - 1 to turn on (or update the options), 0 to turn off
#   options  - comma separated: colours (red,green), line parts (line,crossing), a model name (yolo26n), or
#             for people the model first, then its gestures (pose,left_arm_up,fallen / hand,thumbs_up / expression,smile / face)
@bp.route('/set_detection', methods=['POST'])
def set_detection():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    camera = robot.CAMERA
    detector = request.form.get('detector', '')
    on = request.form.get('on') == '1'
    options = [o for o in request.form.get('options', '').split(',') if o]
    names = {'colour':'detect_colour', 'line':'detect_line', 'object':'detect_object'}
    if detector not in names and detector != 'people':
        return jsonify({'message':'unknown detector'}), 400

    if detector == 'people':
        # Turning on: the chosen model replaces whichever people detector was on. Turning off: all of them stop.
        model = options[0] if options and options[0] in PEOPLE_DETECTORS else 'pose'
        gestures = options[1:]
        for other, name in PEOPLE_DETECTORS.items():
            if not on or other != model:
                camera.remove_detector(name)
        if on:
            if model == 'pose':
                camera.set_pose_gestures(gestures) # with no gestures it still finds people
            elif model == 'hand':
                camera.set_hand_gestures(gestures) # with no gestures it still finds hands
            elif model == 'expression':
                camera.set_expressions(gestures) # with no expressions it still finds faces
            camera.add_detector(PEOPLE_DETECTORS[model]) # loads the model the first time (a second or two)
        current_app.logger.info(f'detection people {model if on else "off"} {gestures}')
        return jsonify({'message':'detection updated', 'detectors':camera.get_detectors()})

    if on and detector == 'colour':
        options = [c for c in options if c in camera.lab_colours]
        camera.set_detection_colours(options)
    elif on and detector == 'line':
        camera.set_line_detection_options(lines='line' in options, crossings='crossing' in options)
    elif on and detector == 'object':
        model = options[0] if options and options[0] in OBJECT_MODELS else 'yolo26n'
        if not camera.load_detection_model(model): # takes a few seconds the first time
            return jsonify({'message':f'could not load {model}'}), 500

    if on and options:
        camera.add_detector(names[detector])
    else:
        camera.remove_detector(names[detector])
    current_app.logger.info(f'detection {detector} {"on" if on else "off"} {options}')
    return jsonify({'message':'detection updated', 'detectors':camera.get_detectors()})

# The latest camera detection data, frame rate and active detectors (polled by both pages)
@bp.route('/detection_data', methods=['GET'])
def detection_data():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False})
    camera = robot.CAMERA
    return jsonify({'loaded':True, 'fps':camera.framerate, 'detectors':camera.get_detectors(),
                    'data':camera.get_detection_data()})

# Turn on detection mode (every detector)
@bp.route('/turn_on_detection', methods=['GET','POST'])
def turn_on_detection():
    current_app.logger.info('turn on detection')
    robot = get_robot()
    if robot:
        robot.CAMERA.detect_all()
    return jsonify({'message':'Detection mode on!!'})

# Turn off detection mode (the Stop all button)
@bp.route('/turn_off_detection', methods=['GET','POST'])
def turn_off_detection():
    current_app.logger.info('turn off detection')
    robot = get_robot()
    if robot:
        robot.CAMERA.end_detection()
    return jsonify({'message':'Detection mode off!!'})


# PICTURE AND FRAME RATE CARD (config page)-----------------------------------------------
# Camera exposure: a short exposure gives a faster frame rate. Saved in the config table as camera.*;
# the robot applies them to the camera when they change (Robot.apply_config).
def saved_camera_settings():
    return {key[len('camera.'):]: value for key, value in CONFIG.get_prefix('camera.').items()}

@bp.route('/camera_settings', methods=['GET'])
def camera_settings():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False, 'settings':saved_camera_settings()})
    return jsonify({'loaded':True, 'settings':robot.CAMERA.get_camera_settings()})

@bp.route('/set_camera_settings', methods=['POST'])
def set_camera_settings():
    refused = admin_only()
    if refused:
        return refused
    robot = get_robot()
    from interfaces.camerainterface import CAMERA_DEFAULTS, CAMERA_FAST
    preset = request.form.get('preset')
    if preset in ('fast', 'default'):
        changes = dict(CAMERA_FAST if preset == 'fast' else CAMERA_DEFAULTS)
    else:
        changes = {}
        try:
            if 'auto_exposure' in request.form:
                changes['auto_exposure'] = request.form['auto_exposure'] == 'true'
            for key in ('exposure_ms', 'gamma', 'brightness', 'min_fps'):
                if key in request.form:
                    changes[key] = float(request.form[key])
        except ValueError:
            return jsonify({'message':'settings must be numbers'})
    try:
        CONFIG.set_many({'camera.' + key: value for key, value in changes.items()}) # the robot applies them
    except (KeyError, ValueError) as e:
        return jsonify({'message':f'settings not saved: {e}'})
    if not robot:
        return jsonify({'message':'saved, used when the robot loads', 'settings':saved_camera_settings()})
    settings = robot.CAMERA.get_camera_settings()
    if settings is None:
        return jsonify({'message':'saved, but the camera can\'t be reached'})
    current_app.logger.info(f'camera settings: {settings}')
    return jsonify({'message':'camera settings changed', 'settings':settings})
