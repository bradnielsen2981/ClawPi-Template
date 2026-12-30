# -*- coding: utf-8 -*-
"""
loggerinterface.py - one place that sets up logging for the whole robot.

Each interface writes to its own file in the logs folder:

    flask.log         the web app (app.py), Flask and anything else not listed below
    robot.log         RobotInterface and robot.py (movement routines, dashboard hold buttons)
    clawpi.log        ClawPi hardware (motors, servos, sensors)
    camera.log        CameraInterface and the detection tasks (colour, line, object, pose)
    lidar.log         LidarInterface
    map.log           MappingInterface, plus the output of the SLAM program it starts
    database.log      Database: SQL errors with the query that caused them
    linefollower.log  LineFollowerInterface (the 4 channel line sensor)
    voice.log         VoiceAgentInterface
    url.log           urlrequestinterface

A log line looks like:

    2026-11-26 10:15:02 ERROR   Database ViewQuery:44 - no such table: userz | SELECT * FROM userz | ()

    (time, level, who logged it, the function and line number, then the message)

Using it in an interface:

    from loggerinterface import get_logger
    logger = get_logger('Camera')                   # the name picks the file from LOG_FILES
    logger = get_logger('Camera.ObjectDetector')    # a part of the camera: goes to camera.log too

Turning logging off (app.py does this with its LOGGING setting):

    from interfaces.loggerinterface import setup_logging
    setup_logging(enabled=False)

The logs folder holds the newest session. When the app starts, setup_logging() moves the last session's files to a
folder in logs/previous named after when that session last logged something, e.g. logs/previous/2026-11-26_10-15-02,
and keeps the newest KEEP_SESSIONS of them. health.log has its own sessions, one for each time healthlog.py is started,
because it can carry on while the app restarts: the earlier ones are logs/previous/health_<date>_<time>.log, and the
newest KEEP_SESSIONS of those are kept too.
A program that doesn't call setup_logging(), such as a test, empties each file it writes to instead.
Warnings and errors are also printed in the terminal.
"""
import logging, os, shutil, sys, time

# app.py imports this file as 'interfaces.loggerinterface', the interfaces import it as 'loggerinterface'.
# Make both names the same module, so there is only one set of settings.
for _name in ('loggerinterface', 'interfaces.loggerinterface'):
    sys.modules.setdefault(_name, sys.modules[__name__])

LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'logs')

PREVIOUS_DIR = os.path.join(LOG_DIR, 'previous') # a folder for each earlier session
KEEP_SESSIONS = 5             # how many earlier sessions to keep, of the app and of the health log
HEALTH_LOG = 'health.log'     # written by healthlog.py, which may be running while the app restarts

# Which file each interface logs to. A dotted name such as 'Camera.ObjectDetector' uses its first part.
LOG_FILES = {
    'Robot': 'robot.log',
    'ClawPi': 'clawpi.log',
    'Camera': 'camera.log',
    'Lidar': 'lidar.log',
    'Mapping': 'map.log',
    'Database': 'database.log',
    'LineFollower': 'linefollower.log',
    'Voice': 'voice.log',
    'URL': 'url.log',
}
FLASK_LOG_FILE = 'flask.log' # everything else: Flask, app.py and other libraries

LOG_FORMAT = '%(asctime)s %(levelname)-7s %(name)s %(funcName)s:%(lineno)d - %(message)s'
DATE_FORMAT = '%Y-%m-%d %H:%M:%S'
CONSOLE_LEVEL = logging.WARNING # warnings and errors are printed in the terminal as well

_settings = {'enabled': True, 'level': logging.INFO}
_formatter = logging.Formatter(LOG_FORMAT, DATE_FORMAT)


def log_path(filename):
    """The full path of a file in the logs folder."""
    return os.path.join(LOG_DIR, filename)


def logging_enabled():
    """True unless setup_logging(enabled=False) has been called."""
    return _settings['enabled']


def _add_handlers(logger, filename):
    """A file in the logs folder plus the terminal (warnings and errors only)."""
    os.makedirs(LOG_DIR, exist_ok=True)
    # delay=True: the file is only opened (and emptied) when the first message arrives,
    # so no empty files are made while logging is off
    file_handler = logging.FileHandler(log_path(filename), mode='w', delay=True)
    file_handler.setFormatter(_formatter)
    console_handler = logging.StreamHandler()
    console_handler.setLevel(CONSOLE_LEVEL)
    console_handler.setFormatter(_formatter)
    logger.addHandler(file_handler)
    logger.addHandler(console_handler)


def get_logger(name):
    """
    Returns the logger for an interface, writing to its file from LOG_FILES.

    Args:
        name (str): The interface name, e.g. 'Camera', or a part of one, e.g. 'Camera.ObjectDetector'.

    Returns:
        logging.Logger
    """
    top = name.split('.')[0]
    parent = logging.getLogger(top)
    if not getattr(parent, '_robot_log_ready', False):
        parent.setLevel(_settings['level'])
        parent.propagate = False # keep its messages out of flask.log
        _add_handlers(parent, LOG_FILES.get(top, top.lower() + '.log'))
        parent._robot_log_ready = True
    return logging.getLogger(name) # a dotted name passes its messages up to the parent's file


def _previous_path(ended, start='', end=''):
    """An unused path in logs/previous (made if needed) for a session that ended at this time."""
    if not os.path.isdir(PREVIOUS_DIR):
        os.makedirs(PREVIOUS_DIR)
        _give_to_owner(PREVIOUS_DIR)
    name = os.path.join(PREVIOUS_DIR, start + time.strftime('%Y-%m-%d_%H-%M-%S', time.localtime(ended)))
    path, number = name + end, 2
    while os.path.exists(path): # never mix two sessions together
        path, number = f'{name}_{number}{end}', number + 1
    return path


def _give_to_owner(folder):
    """Makes a new folder the ubuntu user's, like the logs folder, when run as root."""
    if os.geteuid() == 0:
        owner = os.stat(LOG_DIR)
        os.chown(folder, owner.st_uid, owner.st_gid)


def _too_old(paths):
    """The paths beyond the newest KEEP_SESSIONS. Their names sort by date."""
    paths = sorted(paths)
    return paths[:max(0, len(paths) - KEEP_SESSIONS)]


def keep_last_session():
    """
    Moves the last session's log files to their own folder in logs/previous, and deletes the oldest folders.
    A problem here (a full SD card, say) is only printed: it must never stop the app from starting.
    """
    try:
        files = [entry for entry in os.scandir(LOG_DIR)
                 if entry.is_file() and entry.name.endswith('.log') and entry.name != HEALTH_LOG]
        if any(entry.stat().st_size for entry in files):
            ended = max(entry.stat().st_mtime for entry in files if entry.stat().st_size)
            folder = _previous_path(ended)
            os.makedirs(folder)
            _give_to_owner(folder)
            for entry in files:
                os.replace(entry.path, os.path.join(folder, entry.name))
        if os.path.isdir(PREVIOUS_DIR):
            for old in _too_old(entry.path for entry in os.scandir(PREVIOUS_DIR) if entry.is_dir(follow_symlinks=False)):
                shutil.rmtree(old)
    except OSError as e:
        print(f"Couldn't keep the last session's logs: {e}", file=sys.stderr)


def keep_last_health_log():
    """The same for the health log: healthlog.py calls this when it starts, before it opens health.log."""
    try:
        current = log_path(HEALTH_LOG)
        if os.path.isfile(current) and os.path.getsize(current):
            os.replace(current, _previous_path(os.path.getmtime(current), 'health_', '.log'))
        if os.path.isdir(PREVIOUS_DIR):
            for old in _too_old(entry.path for entry in os.scandir(PREVIOUS_DIR)
                                if entry.is_file() and entry.name.startswith('health_') and entry.name.endswith('.log')):
                os.remove(old)
    except OSError as e:
        print(f"Couldn't keep the last health log: {e}", file=sys.stderr)


def setup_logging(enabled=True, level=logging.INFO):
    """
    Turns all logging on or off and sends everything without its own file to flask.log. The first time, the last
    session's log files are moved to logs/previous (not if logging is off, because then nothing replaces them).
    Call it once, at the start of the program (app.py does).

    Args:
        enabled (bool, optional): False turns off every log file and the terminal warnings. Defaults to True.
        level (int, optional): The least important messages kept: logging.DEBUG (everything, including
                               every SQL query), logging.INFO, logging.WARNING or logging.ERROR. Defaults to INFO.
    """
    _settings['enabled'], _settings['level'] = enabled, level
    for top in LOG_FILES: # loggers made before this call follow the new level too
        existing = logging.getLogger(top)
        if getattr(existing, '_robot_log_ready', False):
            existing.setLevel(level)

    root = logging.getLogger()
    if not getattr(root, '_robot_log_ready', False):
        if enabled:
            keep_last_session() # before any file is opened
        root.setLevel(level)
        _add_handlers(root, FLASK_LOG_FILE)
        root._robot_log_ready = True
    # Flask's web server logs every request (the dashboard polls several times a second), so only its problems
    logging.getLogger('werkzeug').setLevel(logging.WARNING)

    # logging.disable switches off every logger in the program at once, including ones made later
    logging.disable(logging.NOTSET if enabled else logging.CRITICAL)
