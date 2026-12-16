# Use Control + K and Control + 0 to minimise function names

from flask import *
from interfaces.databaseinterface import Database
from interfaces.configinterface import Config
from interfaces.hashinginterface import *
from robot import Robot
from interfaces.loggerinterface import setup_logging
import logging, time, sys, os, signal, threading, uuid
import cv2

#---SETUP LOGGING------------------------------------------------------
# Each interface logs to its own file in the logs folder (see interfaces/loggerinterface.py):
# flask.log, robot.log, camera.log, map.log, database.log ... Each file is emptied when the app starts.
LOGGING = True              # False turns off ALL logging (every log file and the terminal warnings)
LOG_LEVEL = logging.INFO    # logging.DEBUG also logs every SQL query and LLM network step (lots of SD card writes); logging.WARNING only problems
setup_logging(enabled=LOGGING, level=LOG_LEVEL)

#---CONFIGURE APP---------------------------------------------------
app = Flask(__name__)
sys.tracebacklimit = 10
app.config['SECRET_KEY'] = "ClawPi2026"
app.config['TEMPLATES_AUTO_RELOAD'] = True # edited templates show on the next page load (debug mode used to do this)

#---EMBED OBJECTS---------------------------------------------------
DATABASE = Database("databases/test.db") # logs to logs/database.log
CONFIG = Config(DATABASE) # saved settings in the database's config table (logs/config.log), see the Configure Robot page
ROBOT = None
SHUTDOWN_REASON = None # why the robot last shut itself down (e.g. a routine crashed), shown on the dashboard

# Before every request: if the robot has shut itself down (see RobotInterface.emergency_shutdown), forget it,
# so every route below treats it as not loaded and Load Robot makes a new one.
@app.before_request
def forget_shut_down_robot():
    global ROBOT, SHUTDOWN_REASON
    robot = ROBOT
    if robot is not None and robot.is_shutdown:
        SHUTDOWN_REASON = robot.shutdown_reason
        ROBOT = None

#---ONE USER AT A TIME-----------------------------------------------
# Only one browser can be logged in. The logged in browser holds ACTIVE_USER['token'].
# If it goes quiet for LOGIN_TIMEOUT seconds (tab closed without logging out) the lock is released.
LOGIN_TIMEOUT = 60 # the default: the config page's general.login_timeout setting is used when there is one
ACTIVE_USER = {'token': None, 'last_seen': 0}
ACTIVE_USER_LOCK = threading.Lock()
PUBLIC_ROUTES = ('login', 'logout', 'static')

def someone_else_logged_in():
    timeout = CONFIG.get('general.login_timeout', LOGIN_TIMEOUT)
    return ACTIVE_USER['token'] is not None and time.time() - ACTIVE_USER['last_seen'] < timeout

# Runs before every request: only the logged in browser can use the app
@app.before_request
def check_active_user():
    if request.endpoint in PUBLIC_ROUTES:
        return
    with ACTIVE_USER_LOCK:
        is_active = 'token' in session and session['token'] == ACTIVE_USER['token'] and someone_else_logged_in()
        if is_active:
            ACTIVE_USER['last_seen'] = time.time()
    if not is_active:
        session.clear()
        if request.method == 'POST': # dashboard buttons
            return jsonify({'message':'not logged in'}), 401
        return redirect('/') # pages

#---VIEW FUNCTIONS----------------------------------------------------
# Backdoor
@app.route('/backdoor')
def backdoor():
    if session.get('permission') != 'admin': # admin users only
        app.logger.warning(f"Backdoor refused for {request.remote_addr}: not an admin")
        return jsonify({'message':'admin permission required'}), 403
    results = DATABASE.ViewQuery("SELECT * FROM users") if DATABASE else []
    return jsonify(results)

# Login as the admin user
@app.route('/', methods=["GET","POST"])
def login():
    if 'token' in session and session['token'] == ACTIVE_USER['token']:
        return redirect('/dashboard')
    app.logger.info("Login")
    message = None
    if request.method == "POST":
        email = request.form['email']
        password = request.form['password']
        if email == 'admin@admin' and password == 'admin':
            with ACTIVE_USER_LOCK:
                if someone_else_logged_in():
                    app.logger.warning(f"Login refused for {email} from {request.remote_addr}: another user is logged in")
                    message = "Another user is already logged in to the robot. Try again when they log out."
                else:
                    session.clear()
                    session['userid'] = 1
                    session['permission'] = 'admin'
                    session['token'] = uuid.uuid4().hex
                    ACTIVE_USER['token'] = session['token']
                    ACTIVE_USER['last_seen'] = time.time()
                    app.logger.info(f"Login: {email} from {request.remote_addr}")
                    return redirect('./dashboard') #takes 3 seconds for the CAMERA to start
        else:
            app.logger.warning(f"Failed login for {email} from {request.remote_addr}")
            message = "Incorrect email or password."
    return render_template("login.html", data=message)

# Dashboard for the robot
@app.route('/dashboard', methods=['GET','POST'])
def dashboard():
    if not 'userid' in session:
        return redirect('/')
    loaded = 0
    if ROBOT:
        loaded = 1
    return render_template('dashboard.html', robot_loaded=loaded, is_admin=is_admin())

#---CONFIGURE ROBOT PAGE---------------------------------------------------------------------
# Settings are saved in the database's config table (interfaces/configinterface.py) and applied to the robot as
# soon as they change. They can be changed while the robot is off: they are used the next time it loads.
def is_admin():
    return session.get('permission') == 'admin'

def admin_only():
    """None for an admin, otherwise the reply to send back (the config page and its settings are admin only)."""
    if is_admin():
        return None
    app.logger.warning(f"{request.endpoint} refused for {request.remote_addr}: not an admin")
    return jsonify({'message':'admin permission required'}), 403

@app.route('/config', methods=['GET'])
def config():
    if not 'userid' in session:
        return redirect('/')
    if not is_admin():
        return redirect('/dashboard')
    return render_template('config.html', robot_loaded=1 if ROBOT else 0, is_admin=True,
                           settings={kind: CONFIG.all(kind) for kind in ('interface', 'detector', 'general')})

@app.route('/config_values', methods=['GET'])
def config_values():
    refused = admin_only()
    if refused:
        return refused
    kind = request.args.get('type') or None
    return jsonify({'settings':CONFIG.all(kind)})

@app.route('/set_config', methods=['POST'])
def set_config():
    refused = admin_only()
    if refused:
        return refused
    key, value = request.form.get('key', ''), request.form.get('value')
    try:
        value = CONFIG.set(key, value)
    except KeyError:
        return jsonify({'message':f'no setting called {key}'})
    except ValueError as e:
        return jsonify({'message':str(e)})
    return jsonify({'message':'saved', 'key':key, 'value':value})

@app.route('/reset_config', methods=['POST'])
def reset_config():
    refused = admin_only()
    if refused:
        return refused
    key, kind = request.form.get('key') or None, request.form.get('type') or None
    if not key and not kind:
        return jsonify({'message':'say which setting (key) or card (type) to reset'})
    try:
        values = CONFIG.reset(key=key, type=kind)
    except KeyError:
        return jsonify({'message':f'no setting called {key}'})
    except ValueError as e:
        return jsonify({'message':str(e)})
    return jsonify({'message':'reset', 'values':values})

# load the robot
@app.route('/load_robot', methods=['GET','POST'])
def load_robot():
    global ROBOT, SHUTDOWN_REASON
    if not ROBOT:
        app.logger.info('Loading Robot')
        SHUTDOWN_REASON = None
        ROBOT = Robot(DATABASE, CONFIG)
        time.sleep(3) #takes 3 seconds to load the robot
        #ROBOT.SOUND.say("Hello my name is Wally")
    return jsonify({'message':'robot loaded'})

# YOUR FLASK CODE------------------------------------------------------------------------

# Look Down
@app.route('/look_down', methods=['GET','POST'])
def look_down():
    app.logger.info('Looking Down')
    if ROBOT:
        pass #ROBOT.SOUND.say("Looking Down")
    return jsonify({'message':'look down'})

# Stop: ends the task, the routine, any behaviour's manoeuvre, any held dashboard button and any spoken command
@app.route('/stop', methods=['GET','POST'])
def stop():
    app.logger.info('stopping robot')
    if ROBOT:
        ROBOT.override_voice() # also drops spoken commands still running or queued
        ROBOT.stop_task()
    return jsonify({'message':'stop'})

# Start the automated search task (robot.py). start_task runs it on its own thread, so this request returns
# straight away and the dashboard's Stop button still works while it runs.
@app.route('/start_automated_search', methods=['GET','POST'])
def start_automated_search():
    if not ROBOT:
        return jsonify({'message':'robot not loaded'})
    ROBOT.start_task('automated_search')
    return jsonify({'message':'automated search started'})

# Start the face tracking routine (interfaces/robot_routines/face_tracking.py): the camera pans and tilts to keep
# the biggest face in the middle of the picture. Like the task above it runs on its own thread; Stop ends it.
FACE_TRACKING_TIMELIMIT = 300 # seconds before tracking stops by itself

@app.route('/start_face_tracking', methods=['GET','POST'])
def start_face_tracking():
    if not ROBOT:
        return jsonify({'message':'robot not loaded'})
    ROBOT.start_routine('face_tracking', timelimit=FACE_TRACKING_TIMELIMIT)
    return jsonify({'message':'face tracking started'})

# DASHBOARD HOLD-DOWN BUTTONS (movement, claw, camera pan/tilt)----------------------------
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

@app.route('/hold', methods=['POST'])
def hold():
    if not ROBOT:
        return jsonify({'message':'robot not loaded'})
    if not is_newest_hold_request():
        return jsonify({'message':'old request ignored'})
    action = request.form.get('action', '')
    if not ROBOT.hold_action(action):
        return jsonify({'message':'unknown action'}), 400
    pan, tilt = ROBOT.get_camera_angles()
    return jsonify({'message':'holding', 'action':action, 'pan':pan, 'tilt':tilt})

@app.route('/release', methods=['POST'])
def release():
    if not ROBOT:
        return jsonify({'message':'robot not loaded'})
    if not is_newest_hold_request():
        return jsonify({'message':'old request ignored'})
    ROBOT.release_hold()
    pan, tilt = ROBOT.get_camera_angles()
    return jsonify({'message':'released', 'pan':pan, 'tilt':tilt})

# SENSORS CARD---------------------------------------------------------------------------
# Battery voltage, IMU and the 4 channel line follower under the robot (polled by the dashboard)
@app.route('/sensor_data', methods=['GET'])
def sensor_data():
    robot = ROBOT
    if not robot:
        return jsonify({'loaded':False, 'shutdown_reason':SHUTDOWN_REASON})
    imu = robot.get_imu_sensor(timeout=0) # timeout=0: use the latest reading, don't wait
    return jsonify({'loaded':True,
                    'voltage':robot.get_battery_voltage(timeout=0),
                    'board_online':robot.board_online(), # False: the motor board has gone quiet (see clawpiinterface)
                    'imu':imu and {'rpy':imu['rpy'], 'accel':imu['accel'], 'gyro':imu['gyro']},
                    'line':robot.LINE_FOLLOWER.get_line_data(), # sensors, on_line, position, junction
                    'task':robot.task, 'routine':robot.routine, 'behaviours':list(robot.behaviours)})

# SLAM MAP CARD---------------------------------------------------------------------------
# A live picture of the lidar SLAM map (see interfaces/mappinginterface.py), streamed like the camera
MAP_FPS = 2 # map pictures per second sent to the dashboard

def mapstream(robot):
    """Map streaming generator. Ends when the robot is shut down."""
    mapping = robot.MAPPING
    while ROBOT is robot and mapping.status != "Stop":
        frame = mapping.get_jpeg_map_image(quality=70, size=480)
        if frame:
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
        time.sleep(1 / MAP_FPS)

@app.route('/mapfeed')
def mapfeed():
    """Map streaming route. Put this in the src attribute of an img tag."""
    robot = ROBOT
    if not robot:
        return '', 204
    response = Response(mapstream(robot), mimetype='multipart/x-mixed-replace; boundary=frame')
    response.headers['Cache-Control'] = 'no-store'
    return response

# Is the SLAM program running? (polled by the dashboard)
@app.route('/map_status', methods=['GET'])
def map_status():
    robot = ROBOT
    if not robot:
        return jsonify({'loaded':False})
    return jsonify({'loaded':True, 'status':robot.MAPPING.status}) # Init, Ready, Mapping, Fail or Stop

# Start SLAM. Waits (up to 30 s) for the first map, so the dashboard shows a spinner meanwhile.
@app.route('/start_mapping', methods=['POST'])
def start_mapping():
    robot = ROBOT
    if not robot:
        return jsonify({'message':'robot not loaded'})
    app.logger.info('start mapping')
    started = robot.MAPPING.start_mapping()
    return jsonify({'message':'mapping' if started else 'mapping failed - see logs/map.log',
                    'status':robot.MAPPING.status})

# Stop SLAM. The last map stays on screen.
@app.route('/stop_mapping', methods=['POST'])
def stop_mapping():
    robot = ROBOT
    if not robot:
        return jsonify({'message':'robot not loaded'})
    app.logger.info('stop mapping')
    robot.MAPPING.stop_mapping()
    return jsonify({'message':'mapping stopped', 'status':robot.MAPPING.status})


# VOICE AGENT------------------------------------------------------------------------------
# The dashboard's Voice Agent card: turn listening on and off, and show what has been heard.
@app.route('/voice_status', methods=['GET'])
def voice_status():
    robot = ROBOT
    if not robot:
        return jsonify({'loaded':False})
    voice = robot.SOUND
    reply = {'loaded':True, 'available':hasattr(voice, 'transcript'),
             'listening':getattr(voice, 'listening', False),
             'state':getattr(voice, 'state', 'off') if getattr(voice, 'listening', False) else 'off',
             'sound_level':round(getattr(voice, 'sound_level', 0)),
             'min_command_level':getattr(voice, 'min_command_level', 0), # quieter speech is ignored
             'transcript':[dict(line) for line in getattr(voice, 'transcript', [])]}
    if request.args.get('backends') and hasattr(voice, 'describe_backends'):
        reply['backends'] = voice.describe_backends() # slower (checks for Ollama), so only when asked
    return jsonify(reply)

@app.route('/start_listening', methods=['POST'])
def start_listening():
    robot = ROBOT
    if not robot:
        return jsonify({'message':'robot not loaded'})
    app.logger.info('start listening')
    robot.SOUND.start_listening(wake_word=False) # Listen = hear commands straight away, no "Hello Hiwonder"
    return jsonify({'message':'listening', 'listening':getattr(robot.SOUND, 'listening', False)})

@app.route('/stop_listening', methods=['POST'])
def stop_listening():
    robot = ROBOT
    if not robot:
        return jsonify({'message':'robot not loaded'})
    app.logger.info('stop listening')
    robot.SOUND.stop_listening()
    return jsonify({'message':'not listening', 'listening':False})

# The live microphone for the dashboard's "Hear mic" button: raw 16 kHz mono 16 bit samples, played by the
# browser with Web Audio (see static/js/dashboard.js). Shares the microphone with listening, so both work at once.
def micstream(robot):
    stream = robot.SOUND.stream_microphone()
    try:
        for samples in stream:
            if ROBOT is not robot: # the robot was shut down
                break
            yield samples
    finally:
        stream.close()

@app.route('/micfeed')
def micfeed():
    robot = ROBOT
    if not robot or not hasattr(robot.SOUND, 'stream_microphone'):
        return '', 204
    response = Response(micstream(robot), mimetype='application/octet-stream')
    response.headers['Cache-Control'] = 'no-store'
    response.headers['X-Sample-Rate'] = '16000'
    return response

# A command typed in the Voice Agent card: handled like speech (language model + tools), reply shown in the transcript
@app.route('/type_command', methods=['POST'])
def type_command():
    robot = ROBOT
    if not robot or not hasattr(robot.SOUND, 'type_command'):
        return jsonify({'message':'voice agent not running'})
    text = request.form.get('text', '').strip()[:500]
    if not text:
        return jsonify({'message':'nothing typed'})
    robot.SOUND.type_command(text, speak=request.form.get('speak', 'true') == 'true')
    return jsonify({'message':'sent'})

# Language model, API keys and speech engines (the "Brain" part of the Voice Agent card).
# The keys are saved in secrets/llm_settings.json (in .gitignore) and are never sent back to the browser.
@app.route('/llm_settings', methods=['GET'])
def llm_settings():
    robot = ROBOT
    if not robot:
        return jsonify({'loaded':False})
    if not hasattr(robot.SOUND, 'get_llm_settings'):
        return jsonify({'loaded':True, 'available':False})
    return jsonify({'loaded':True, 'available':True, 'settings':robot.SOUND.get_llm_settings()})

@app.route('/set_llm_settings', methods=['POST'])
def set_llm_settings():
    refused = admin_only()
    if refused:
        return refused
    robot = ROBOT
    if not robot or not hasattr(robot.SOUND, 'set_llm_settings'):
        return jsonify({'message':'voice agent not running'})
    form = request.form
    changes = {key: form[key] for key in ('provider', 'model', 'speech_to_text', 'voice') if key in form}
    if form.get('api_key', '').strip():
        changes['api_key'] = form['api_key']   # a new key (an empty box keeps the saved one)
    if form.get('clear_key') == 'true':
        changes['api_key'] = ''
    if 'stop_word' in form:
        changes['stop_word'] = form['stop_word'] == 'true'
    try:
        settings = robot.SOUND.set_llm_settings(**changes)
    except ValueError as e:
        return jsonify({'message':str(e)})
    app.logger.info(f"voice settings changed: {sorted(k for k in changes if k != 'api_key')}" +
                    (' and an API key' if 'api_key' in changes else ''))
    return jsonify({'message':'settings saved', 'settings':settings})

@app.route('/test_llm', methods=['POST'])
def test_llm():
    robot = ROBOT
    if not robot or not hasattr(robot.SOUND, 'test_llm'):
        return jsonify({'ok':False, 'message':'voice agent not running'})
    return jsonify(robot.SOUND.test_llm())

# Piper voices and speaker volume (the "Voice and volume" part of the Voice Agent card)
@app.route('/voice_settings', methods=['GET'])
def voice_settings():
    robot = ROBOT
    if not robot:
        return jsonify({'loaded':False})
    voice = robot.SOUND
    if not hasattr(voice, 'list_piper_voices'):
        return jsonify({'loaded':True, 'available':False})
    return jsonify({'loaded':True, 'available':True, 'voices':voice.list_piper_voices(),
                    'voice':voice.get_piper_voice(), 'volume':voice.get_volume()})

@app.route('/set_piper_voice', methods=['POST'])
def set_piper_voice():
    refused = admin_only()
    if refused:
        return refused
    robot = ROBOT
    if not robot or not hasattr(robot.SOUND, 'set_piper_voice'):
        return jsonify({'message':'voice not available'})
    name = request.form.get('voice', '')
    if not robot.SOUND.set_piper_voice(name, save=False):
        return jsonify({'message':f'no Piper voice called {name}'})
    CONFIG.set('voice.piper_voice', name, notify=False) # already in use, just remember it
    app.logger.info(f'piper voice: {name}')
    return jsonify({'message':'voice changed', 'voice':robot.SOUND.get_piper_voice()})

@app.route('/say_test_phrase', methods=['POST'])
def say_test_phrase():
    robot = ROBOT
    if not robot:
        return jsonify({'message':'robot not loaded'})
    text = request.form.get('text', '').strip()[:300]
    if not text:
        return jsonify({'message':'nothing to say'})
    if request.form.get('voice') and hasattr(robot.SOUND, 'set_piper_voice'):
        if robot.SOUND.set_piper_voice(request.form['voice'], save=False):
            CONFIG.set('voice.piper_voice', robot.SOUND.get_piper_voice(), notify=False)
    robot.SOUND.stop_speaking() # a new test replaces one still being spoken
    robot.SOUND.say(text, voice='piper')
    return jsonify({'message':'speaking'})

@app.route('/set_volume', methods=['POST'])
def set_volume():
    refused = admin_only()
    if refused:
        return refused
    robot = ROBOT
    if not robot:
        return jsonify({'message':'robot not loaded'})
    try:
        volume = max(0, min(100, int(float(request.form.get('volume', '')))))
    except ValueError:
        return jsonify({'message':'volume must be a number 0-100'})
    CONFIG.set('voice.volume', volume) # saved, and the robot sets the speaker (Robot.apply_config)
    reply_volume = robot.SOUND.get_volume() if hasattr(robot.SOUND, 'get_volume') else volume
    return jsonify({'message':'volume set', 'volume':reply_volume})


# DASHBOARD CAMERA CONTROLS---------------------------------------------------------------

# Camera exposure (the Picture and frame rate card on the config page): a short exposure gives a faster frame rate.
# Saved in the config table as camera.*; the robot applies them to the camera when they change.
def saved_camera_settings():
    return {key[len('camera.'):]: value for key, value in CONFIG.get_prefix('camera.').items()}

@app.route('/camera_settings', methods=['GET'])
def camera_settings():
    robot = ROBOT
    if not robot:
        return jsonify({'loaded':False, 'settings':saved_camera_settings()})
    return jsonify({'loaded':True, 'settings':robot.CAMERA.get_camera_settings()})

@app.route('/set_camera_settings', methods=['POST'])
def set_camera_settings():
    refused = admin_only()
    if refused:
        return refused
    robot = ROBOT
    from interfaces.camerainterface import CAMERA_DEFAULTS, CAMERA_FAST
    preset = request.form.get('preset')
    if preset in ('fast', 'default'):
        changes = dict(CAMERA_FAST if preset == 'fast' else CAMERA_DEFAULTS)
    else:
        changes = {}
        try:
            if 'auto_exposure' in request.form:
                changes['auto_exposure'] = request.form['auto_exposure'] == 'true'
            for key in ('exposure_ms', 'gamma', 'brightness'):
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
    app.logger.info(f'camera settings: {settings}')
    return jsonify({'message':'camera settings changed', 'settings':settings})

# Models the dashboard's Detect Object menu can load (see interfaces/camera_detectors/detect_object.py)
OBJECT_MODELS = ['yolo26n', 'best_traffic_26', 'best_garbage_26', 'best_FourLineFollowing']

# Point the camera straight ahead (pan and tilt are hold-down buttons, see /hold)
@app.route('/camera_centre', methods=['POST'])
def camera_centre():
    if not ROBOT:
        return jsonify({'message':'robot not loaded'})
    pan, tilt = ROBOT.centre_camera_view()
    return jsonify({'message':'camera centred', 'pan':pan, 'tilt':tilt})

# Save the camera picture (as shown, with detections drawn) in static/photos. Replies with its web address.
@app.route('/save_photo', methods=['POST'])
def save_photo():
    robot = ROBOT
    if not robot:
        return jsonify({'message':'robot not loaded'})
    path = robot.CAMERA.save_frame_as_image()
    if not path:
        return jsonify({'message':'no picture to save'})
    url = '/static/photos/' + os.path.basename(path)
    app.logger.info(f'photo saved: {path}')
    return jsonify({'message':'saved', 'url':url})

# COLOUR CALIBRATION (config page)-----------------------------------------------------------
# Changes the LAB colour ranges the camera uses straight away; Save writes them to Hiwonder's lab_config.yaml
# (with a dated backup), so they are kept and shared with lab_tool. See interfaces/labcolourinterface.py.
from interfaces import labcolourinterface as LAB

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
    if not ROBOT:
        return None, jsonify({'message':'robot not loaded'})
    return ROBOT.CAMERA, None

@app.route('/lab_colours', methods=['GET'])
def lab_colours():
    camera, refused = calibration_camera()
    return refused or lab_reply(camera)

@app.route('/set_lab_colour', methods=['POST'])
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

@app.route('/delete_lab_colour', methods=['POST'])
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

@app.route('/sample_lab_colour', methods=['POST'])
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

@app.route('/save_lab_colours', methods=['POST'])
def save_lab_colours():
    camera, refused = calibration_camera()
    if refused:
        return refused
    try:
        backup = LAB.save_lab_colours(camera.lab_colours)
    except (OSError, ValueError) as e:
        return jsonify({'message':f'not saved: {e}'})
    app.logger.info(f'colour calibration saved (backup {backup})')
    return lab_reply(camera, 'saved' + (f' (old file kept as {backup})' if backup else ''))

@app.route('/revert_lab_colours', methods=['POST'])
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
    """The Colour Calibration card's preview: what the colour detector sees for one colour, about 8 times a second.
    It reads the camera's colours every time, so a slider change shows on the next picture."""
    while camera.status == "Running":
        frame = camera.get_rgb_frame()
        if frame is not None:
            picture, _ = LAB.mask_picture(frame, camera.lab_colours.get(colour), view)
            ok, jpeg = cv2.imencode('.jpg', picture, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            if ok:
                yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg.tobytes() + b'\r\n'
        time.sleep(0.12)

@app.route('/maskfeed')
def maskfeed():
    """Put this in an img tag's src: /maskfeed?colour=red&view=mask (or view=picture)."""
    if not is_admin() or not ROBOT:
        return '', 204
    view = 'picture' if request.args.get('view') == 'picture' else 'mask'
    response = Response(maskstream(ROBOT.CAMERA, request.args.get('colour', ''), view),
                        mimetype='multipart/x-mixed-replace; boundary=frame')
    response.headers['Cache-Control'] = 'no-store'
    return response

# The dashboard's Detect People menu runs one of these MediaPipe detectors at a time (pose and hand are heavy)
PEOPLE_DETECTORS = {'pose':'detect_pose', 'face':'detect_face', 'hand':'detect_hand', 'expression':'detect_expression'}

# Turn one detector on or off. Form fields:
#   detector - colour, line, object or people
#   on       - 1 to turn on (or update the options), 0 to turn off
#   options  - comma separated: colours (red,green), line parts (line,crossing), a model name (yolo26n), or
#             for people the model first, then its gestures (pose,left_arm_up,fallen / hand,thumbs_up / expression,smile / face)
@app.route('/set_detection', methods=['POST'])
def set_detection():
    if not ROBOT:
        return jsonify({'message':'robot not loaded'})
    camera = ROBOT.CAMERA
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
        app.logger.info(f'detection people {model if on else "off"} {gestures}')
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
    app.logger.info(f'detection {detector} {"on" if on else "off"} {options}')
    return jsonify({'message':'detection updated', 'detectors':camera.get_detectors()})

# The latest camera detection data, frame rate and active detectors (polled by the dashboard)
@app.route('/detection_data', methods=['GET'])
def detection_data():
    if not ROBOT:
        return jsonify({'loaded':False})
    camera = ROBOT.CAMERA
    return jsonify({'loaded':True, 'fps':camera.framerate, 'detectors':camera.get_detectors(),
                    'data':camera.get_detection_data()})

# CAMERA CODE-(do not touch this!!)-------------------------------------------------------

# Continually gets the frame from the pi camera
def videostream(camera):
    """Video streaming generator function. Ends the stream when the camera stops."""
    # camera is kept locally so shutdown_robot() setting ROBOT = None can't crash the stream
    while camera.status == "Running":
        frame = camera.get_jpeg_frame() #can change quality to test efficiency
        if not frame:
            break
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')

# Embeds the videofeed by returning a continual stream as above
@app.route('/videofeed')
def videofeed():
    """Video streaming route. Put this in the src attribute of an img tag."""
    robot = ROBOT
    if not robot:
        return '', 204
    response = Response(videostream(robot.CAMERA), mimetype='multipart/x-mixed-replace; boundary=frame')
    response.headers['Cache-Control'] = 'no-store' # a live stream: never keep a copy
    return response

# Turn on detection mode
@app.route('/turn_on_detection', methods=['GET','POST'])
def turn_on_detection():
    app.logger.info('turn on detection')
    if ROBOT:
        ROBOT.CAMERA.detect_all()
    return jsonify({'message':'Detection mode on!!'})

# Turn off detection mode
@app.route('/turn_off_detection', methods=['GET','POST'])
def turn_off_detection():
    app.logger.info('turn off detection')
    if ROBOT:
        ROBOT.CAMERA.end_detection()
    return jsonify({'message':'Detection mode off!!'})

# Log out
@app.route('/logout')
def logout():
    app.logger.info('logging off')
    with ACTIVE_USER_LOCK:
        if session.get('token') and session.get('token') == ACTIVE_USER['token']:
            ACTIVE_USER['token'] = None # free the robot for the next user
    session.clear()
    return redirect('/')

# Shut down the robot
@app.route('/shutdown_robot', methods=['GET','POST'])
def shutdown_robot():
    app.logger.info("Shutting down robot")
    global ROBOT
    if ROBOT:
        ROBOT.shutdown() # stops motors, mapping, lidar and camera, then releases the ROS connection
        time.sleep(0.5)
        #ROBOT.SOUND.say("Goodbye")
        ROBOT = None
    return jsonify({'message':'Shutting Down'})

# Keeps the login alive while the dashboard is open (the check is done in check_active_user)
@app.route('/heartbeat', methods=['POST'])
def heartbeat():
    return jsonify({'message':'ok'})

# Exit the web server
@app.route('/exit', methods=['GET','POST'])
def exit_app():
    app.logger.info("Exiting")
    shutdown_robot()
    # Safely sends an interrupt signal to the current process
    os.kill(os.getpid(), signal.SIGINT)
    return jsonify({'message':'Exiting'})

#---------------------------------------------------------------------------
# main method called web server application
if __name__ == '__main__':
    # Stopping the app with a signal (Ctrl+C, VS Code's stop button, or "Stop web server" on the LCD menu, which
    # sends SIGTERM) still shuts the robot down safely: the signal ends app.run and the finally below runs.
    def stop_on_sigterm(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop_on_sigterm)
    try:
        # CRITICAL: use_reloader=False prevents Flask from spawning a second process
        # which crashes the robot's hardware GPIO and Camera connections.
        # debug=False: Flask's debugger lets anyone on the network run code on the robot, and slows it down.
        # Errors still go to logs/flask.log. (Set debug=True only on a private network while fixing a bug.)
        app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)
    except KeyboardInterrupt:
        pass
    finally:
        with app.app_context(): # shutdown_robot() is a route, and its jsonify() needs the app context
            shutdown_robot() # stops the motors and releases the camera, lidar and ROS connection (if loaded)