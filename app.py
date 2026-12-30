# The web app: run this file to start the robot's website (http://<robot>:5000).
#
# This file only sets the app up: logging, logging in (one user at a time), loading and shutting down the robot,
# and exiting. The routes for each part of the website are in the routes folder, one file per feature:
#
#   routes/student.py             YOUR FLASK CODE - add your own routes here
#   routes/dashboard.py           the Dashboard page: movement and claw buttons, Stop, sensors, SLAM map
#   routes/tester.py              the Robot Tester card: play the routines in robot_routines/
#   routes/camera.py              the video stream, detection buttons and data, camera picture settings
#   routes/voice.py               the voice agent: listening, typed commands, language model, voice and volume
#   routes/config.py              the Configure Robot page and its saved settings
#   routes/colour_calibration.py  the Colour Calibration card
#   routes/shared.py              what they all use: get_robot(), CONFIG, DATABASE, admin_only()
#
# Each route file makes a Blueprint (a group of routes) called bp; they are all added to the app at the bottom.
# Use Control + K and Control + 0 to minimise function names

from flask import *
from interfaces.loggerinterface import setup_logging
import logging, time, sys, os, signal, threading, uuid

#---SETUP LOGGING------------------------------------------------------
# Each interface logs to its own file in the logs folder (see interfaces/loggerinterface.py):
# flask.log, robot.log, camera.log, map.log, database.log ... When the app starts, the last session's files are
# moved to logs/previous, which keeps the last few sessions.
# This comes first, so everything made below logs to the right place.
LOGGING = True              # False turns off ALL logging (every log file and the terminal warnings)
LOG_LEVEL = logging.INFO    # logging.DEBUG also logs every SQL query and LLM network step (lots of SD card writes); logging.WARNING only problems
setup_logging(enabled=LOGGING, level=LOG_LEVEL)

from interfaces.hashinginterface import *
from routes.shared import DATABASE, CONFIG, get_robot, load_robot as start_robot, shutdown_robot as stop_robot
from routes import student, dashboard, tester, camera, voice, config, colour_calibration, lcd

#---CONFIGURE APP---------------------------------------------------
app = Flask(__name__)
sys.tracebacklimit = 10
app.config['SECRET_KEY'] = "ClawPi2026"
app.config['TEMPLATES_AUTO_RELOAD'] = True # edited templates show on the next page load (debug mode used to do this)

#---ONE USER AT A TIME-----------------------------------------------
# Only one browser can be logged in. The logged in browser holds ACTIVE_USER['token'].
# If it goes quiet for LOGIN_TIMEOUT seconds (tab closed without logging out) the lock is released.
LOGIN_TIMEOUT = 60 # the default: the config page's general.login_timeout setting is used when there is one
ACTIVE_USER = {'token': None, 'last_seen': 0}
ACTIVE_USER_LOCK = threading.Lock()
PUBLIC_ROUTES = ('login', 'logout', 'static') # the only pages that work without logging in

# healthlog.py times /sensor_data without logging in. Only that one read-only route, and only from the robot itself.
def is_health_log():
    return (request.endpoint == 'dashboard.sensor_data' and request.remote_addr == '127.0.0.1'
            and 'X-Health-Log' in request.headers)

def someone_else_logged_in():
    timeout = CONFIG.get('general.login_timeout', LOGIN_TIMEOUT)
    return ACTIVE_USER['token'] is not None and time.time() - ACTIVE_USER['last_seen'] < timeout

# Runs before every request (in every route file): only the logged in browser can use the app
@app.before_request
def check_active_user():
    if request.endpoint in PUBLIC_ROUTES or is_health_log():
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

#---LOGGING IN AND OUT------------------------------------------------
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

# Log out
@app.route('/logout')
def logout():
    app.logger.info('logging off')
    with ACTIVE_USER_LOCK:
        if session.get('token') and session.get('token') == ACTIVE_USER['token']:
            ACTIVE_USER['token'] = None # free the robot for the next user
    session.clear()
    return redirect('/')

# Keeps the login alive while a page is open (the check is done in check_active_user)
@app.route('/heartbeat', methods=['POST'])
def heartbeat():
    return jsonify({'message':'ok'})

# Backdoor
@app.route('/backdoor')
def backdoor():
    if session.get('permission') != 'admin': # admin users only
        app.logger.warning(f"Backdoor refused for {request.remote_addr}: not an admin")
        return jsonify({'message':'admin permission required'}), 403
    results = DATABASE.ViewQuery("SELECT * FROM users") if DATABASE else []
    return jsonify(results)

#---LOAD, SHUT DOWN AND EXIT------------------------------------------
# Load the robot (Load Robot button)
@app.route('/load_robot', methods=['GET','POST'])
def load_robot():
    start_robot() # takes about 3 seconds
    return jsonify({'message':'robot loaded'})

# Shut down the robot (Shutdown Robot button)
@app.route('/shutdown_robot', methods=['GET','POST'])
def shutdown_robot():
    app.logger.info("Shutting down robot")
    stop_robot() # stops motors, mapping, lidar and camera, then releases the ROS connection
    return jsonify({'message':'Shutting Down'})

# Exit the web server
@app.route('/exit', methods=['GET','POST'])
def exit_app():
    app.logger.info("Exiting")
    stop_robot()
    # Safely sends an interrupt signal to the current process
    os.kill(os.getpid(), signal.SIGINT)
    return jsonify({'message':'Exiting'})

#---THE ROUTE FILES---------------------------------------------------
# Add each file's routes to the app. A new route file needs a line here too.
for routes in (student, dashboard, tester, camera, voice, config, colour_calibration, lcd):
    app.register_blueprint(routes.bp)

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
        stop_robot() # stops the motors and releases the camera, lidar and ROS connection (if loaded)
