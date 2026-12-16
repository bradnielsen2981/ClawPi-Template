# The Colour Calibration card (config page, admin users only).
# Changes the LAB colour ranges the camera uses straight away; Save writes them to Hiwonder's lab_config.yaml
# (with a dated backup), so they are kept and shared with lab_tool. See interfaces/labcolourinterface.py.

import time
import cv2
from flask import Blueprint, request, jsonify, Response, current_app
from routes.shared import get_robot, is_admin, admin_only
from interfaces import labcolourinterface as LAB

bp = Blueprint('colour_calibration', __name__)


def lab_reply(camera, message='ok'):
    """The camera's colours, whether they differ from the file, and the backups (for the card)."""
    try:
        saved = LAB.load_lab_colours()
    except Exception as e:
        saved = None
        message = f'{message} (the colour file could not be read: {e})'
    return jsonify({'message':message, 'colours':camera.lab_colours, 'unsaved':camera.lab_colours != saved,
                    'backups':LAB.list_backups()})

def calibration_camera():
    """(camera, None) if the robot is loaded and the user is an admin, otherwise (None, reply)."""
    refused = admin_only()
    if refused:
        return None, refused
    robot = get_robot()
    if not robot:
        return None, jsonify({'message':'robot not loaded'})
    return robot.CAMERA, None

@bp.route('/lab_colours', methods=['GET'])
def lab_colours():
    camera, refused = calibration_camera()
    return refused or lab_reply(camera)

@bp.route('/set_lab_colour', methods=['POST'])
def set_lab_colour():
    """name, min (L,a,b) and max (L,a,b): changes or adds one colour in the camera (not saved yet)."""
    camera, refused = calibration_camera()
    if refused:
        return refused
    try:
        name = LAB.check_name(request.form.get('name'))
        lab_min, lab_max = LAB.check_range(request.form.get('min', '').split(','), request.form.get('max', '').split(','))
    except ValueError as e:
        return jsonify({'message':str(e)})
    camera.lab_colours = dict(camera.lab_colours, **{name: {'min':lab_min, 'max':lab_max}}) # replaced, not changed in place
    return lab_reply(camera, 'changed')

@bp.route('/delete_lab_colour', methods=['POST'])
def delete_lab_colour():
    camera, refused = calibration_camera()
    if refused:
        return refused
    name = request.form.get('name', '')
    if name not in camera.lab_colours:
        return jsonify({'message':f'no colour called {name}'})
    camera.lab_colours = {n: r for n, r in camera.lab_colours.items() if n != name}
    camera.set_detection_colours([c for c in camera.get_detection_colours() if c != name]) # stop looking for it
    return lab_reply(camera, 'deleted')

@bp.route('/sample_lab_colour', methods=['POST'])
def sample_lab_colour():
    """name, x and y (fractions of the picture), tolerance: sets the colour's range from that spot of the picture."""
    camera, refused = calibration_camera()
    if refused:
        return refused
    frame = camera.get_rgb_frame()
    if frame is None:
        return jsonify({'message':'no camera picture yet'})
    try:
        name = LAB.check_name(request.form.get('name'))
        x, y = float(request.form.get('x', '')), float(request.form.get('y', ''))
        tolerance = max(0, min(100, int(float(request.form.get('tolerance', 20)))))
    except ValueError as e:
        return jsonify({'message':str(e) if 'colour name' in str(e) else 'x, y and tolerance must be numbers'})
    lab_min, lab_max = LAB.sample_range(frame, x, y, tolerance=tolerance)
    camera.lab_colours = dict(camera.lab_colours, **{name: {'min':lab_min, 'max':lab_max}})
    return lab_reply(camera, 'sampled')

@bp.route('/save_lab_colours', methods=['POST'])
def save_lab_colours():
    camera, refused = calibration_camera()
    if refused:
        return refused
    try:
        backup = LAB.save_lab_colours(camera.lab_colours)
    except (OSError, ValueError) as e:
        return jsonify({'message':f'not saved: {e}'})
    current_app.logger.info(f'colour calibration saved (backup {backup})')
    return lab_reply(camera, 'saved' + (f' (old file kept as {backup})' if backup else ''))

@bp.route('/revert_lab_colours', methods=['POST'])
def revert_lab_colours():
    """Undo: puts the camera's colours back to the ones in the file, or (backup=name) in one of the backups."""
    camera, refused = calibration_camera()
    if refused:
        return refused
    backup = request.form.get('backup')
    try:
        colours = LAB.load_backup(backup) if backup else LAB.load_lab_colours()
    except Exception as e:
        return jsonify({'message':f'could not read the colours: {e}'})
    camera.lab_colours = colours
    return lab_reply(camera, f'loaded {backup} (press Save to keep it)' if backup else 'changes undone')

def maskstream(camera, colour, view):
    """The card's preview: what the colour detector sees for one colour, about 8 times a second.
    It reads the camera's colours every time, so a slider change shows on the next picture."""
    while camera.status == "Running":
        frame = camera.get_rgb_frame()
        if frame is not None:
            picture, _ = LAB.mask_picture(frame, camera.lab_colours.get(colour), view)
            ok, jpeg = cv2.imencode('.jpg', picture, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            if ok:
                yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg.tobytes() + b'\r\n'
        time.sleep(0.12)

@bp.route('/maskfeed')
def maskfeed():
    """Put this in an img tag's src: /maskfeed?colour=red&view=mask (or view=picture)."""
    robot = get_robot()
    if not is_admin() or not robot:
        return '', 204
    view = 'picture' if request.args.get('view') == 'picture' else 'mask'
    response = Response(maskstream(robot.CAMERA, request.args.get('colour', ''), view),
                        mimetype='multipart/x-mixed-replace; boundary=frame')
    response.headers['Cache-Control'] = 'no-store'
    return response
