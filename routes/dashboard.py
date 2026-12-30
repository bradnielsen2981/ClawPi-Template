# The Dashboard page and its cards that drive the robot: the hold-down buttons (movement, claw, camera pan/tilt),
# Stop, Pause, Resume, the Sensors card and the SLAM Map card.
# (The camera and detection routes, which the Configure Robot page uses too, are in routes/camera.py.)

import threading, time
from flask import Blueprint, request, jsonify, render_template, redirect, session, Response, current_app
from routes.shared import get_robot, shutdown_reason, is_admin

bp = Blueprint('dashboard', __name__)


# Dashboard for the robot
@bp.route('/dashboard', methods=['GET','POST'])
def dashboard():
    if not 'userid' in session:
        return redirect('/')
    return render_template('dashboard.html', robot_loaded=1 if get_robot() else 0, is_admin=is_admin())

# Stop: ends the behaviours, the routine, any held dashboard button and any spoken command
@bp.route('/stop', methods=['GET','POST'])
def stop():
    current_app.logger.info('stopping robot')
    robot = get_robot()
    if robot:
        robot.override_voice() # also drops spoken commands still running or queued
        robot.stop_task()
        return jsonify({'message':'stop', **robot.run_state()})
    return jsonify({'message':'stop'})

# Pause: the wheels stop and the task or routine waits. Driving by hand pauses it too (see hold_action).
@bp.route('/pause', methods=['POST'])
def pause():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    return jsonify({'message':'paused' if robot.pause() else 'nothing to pause', **robot.run_state()})

# Resume: it carries on from where it was
@bp.route('/resume', methods=['POST'])
def resume():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    return jsonify({'message':'resumed' if robot.resume() else 'nothing to resume', **robot.run_state()})

# HOLD-DOWN BUTTONS (movement, claw, camera pan/tilt)------------------------------------
# The dashboard sends /hold every 0.5 s while a button is held and /release when it is let go.
# If the robot hears nothing for 1.5 seconds it stops by itself (see HOLD_TIMEOUT in robotinterface.py).
# Each request carries a rising 'seq' number. Requests can arrive out of order, so an older one is ignored:
# a late /hold must never restart the robot after the button was released.
HOLD_SEQ = {'last': 0}
HOLD_SEQ_LOCK = threading.Lock()

def is_newest_hold_request():
    try:
        seq = int(request.form.get('seq', 0))
    except ValueError:
        return False
    with HOLD_SEQ_LOCK:
        if seq and seq <= HOLD_SEQ['last']:
            return False
        HOLD_SEQ['last'] = max(seq, HOLD_SEQ['last'])
        return True

@bp.route('/hold', methods=['POST'])
def hold():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    if not is_newest_hold_request():
        return jsonify({'message':'old request ignored'})
    action = request.form.get('action', '')
    if not robot.hold_action(action):
        return jsonify({'message':'unknown action'}), 400
    pan, tilt = robot.get_camera_angles()
    return jsonify({'message':'holding', 'action':action, 'pan':pan, 'tilt':tilt, **robot.run_state()})

@bp.route('/release', methods=['POST'])
def release():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    if not is_newest_hold_request():
        return jsonify({'message':'old request ignored'})
    robot.release_hold()
    pan, tilt = robot.get_camera_angles()
    return jsonify({'message':'released', 'pan':pan, 'tilt':tilt})


# SENSORS CARD---------------------------------------------------------------------------
# Battery voltage, IMU and the 4 channel line follower under the robot. Both pages poll this every second: it also
# tells them what is running and why the robot shut itself down, if it did.
@bp.route('/sensor_data', methods=['GET'])
def sensor_data():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False, 'shutdown_reason':shutdown_reason()})
    imu = robot.get_imu_sensor(timeout=0) # timeout=0: use the latest reading, don't wait
    return jsonify({'loaded':True,
                    'voltage':robot.get_battery_voltage(timeout=0),
                    'battery_low':robot.battery_low, # True: below LOW_BATTERY for a while (see clawpiinterface)
                    'board_online':robot.board_online(), # False: the motor board has gone quiet (see clawpiinterface)
                    'imu':imu and {'rpy':imu['rpy'], 'accel':imu['accel'], 'gyro':imu['gyro']},
                    'line':robot.LINE_FOLLOWER.get_line_data(), # sensors, on_line, position, junction
                    'task':robot.task, 'routine':robot.routine,
                    **robot.run_state()}) # what is running and whether it is paused


# SLAM MAP CARD---------------------------------------------------------------------------
# A live picture of the lidar SLAM map (see interfaces/mappinginterface.py), streamed like the camera
MAP_FPS = 2 # map pictures per second sent to the dashboard

def mapstream(robot):
    """Map streaming generator. Ends when the robot is shut down."""
    mapping = robot.MAPPING
    while get_robot() is robot and mapping.status != "Stop":
        frame = mapping.get_jpeg_map_image(quality=70, size=480)
        if frame:
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
        time.sleep(1 / MAP_FPS)

@bp.route('/mapfeed')
def mapfeed():
    """Map streaming route. Put this in the src attribute of an img tag."""
    robot = get_robot()
    if not robot:
        return '', 204
    response = Response(mapstream(robot), mimetype='multipart/x-mixed-replace; boundary=frame')
    response.headers['Cache-Control'] = 'no-store'
    return response

# Is the SLAM program running? (polled by the dashboard)
@bp.route('/map_status', methods=['GET'])
def map_status():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False})
    return jsonify({'loaded':True, 'status':robot.MAPPING.status}) # Init, Ready, Mapping, Fail or Stop

# Start SLAM. Waits (up to 30 s) for the first map, so the dashboard shows a spinner meanwhile.
@bp.route('/start_mapping', methods=['POST'])
def start_mapping():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    current_app.logger.info('start mapping')
    started = robot.MAPPING.start_mapping()
    return jsonify({'message':'mapping' if started else 'mapping failed - see logs/map.log',
                    'status':robot.MAPPING.status})

# Stop SLAM. The last map stays on screen.
@bp.route('/stop_mapping', methods=['POST'])
def stop_mapping():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    current_app.logger.info('stop mapping')
    robot.MAPPING.stop_mapping()
    return jsonify({'message':'mapping stopped', 'status':robot.MAPPING.status})
