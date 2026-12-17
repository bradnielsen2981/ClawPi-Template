#----------------------------------------------------------------------------
# Robot settings saved in the database's `config` table (see CONFIG_PLAN.md).
#
# Every setting has a key '<owner>.<name>' (e.g. 'camera.gamma', 'detect_face.confidence_level'), a type that
# decides which card it shows on (interface, detector or general), a datatype, limits and a label for the page.
# DEFAULTS below is the list of settings: a new entry appears in the table the next time the app starts, and a
# value someone has changed is never overwritten.
#
#   CONFIG = Config(DATABASE)
#   CONFIG.get('camera.gamma')          -> 200
#   CONFIG.set('camera.gamma', 250)     -> 250 (clamped to min/max, saved, listeners told)
#   CONFIG.on_change(callback)          -> callback({'camera.gamma': 250}) after every change
#
# Values are kept in memory, so reading a setting every frame never touches the SD card.
#----------------------------------------------------------------------------
import json, os, sys, threading

sys.path.append(os.path.abspath(os.path.dirname(__file__)))
from loggerinterface import get_logger

TYPES = ('interface', 'detector', 'general')
DATATYPES = ('int', 'float', 'bool', 'text', 'choice')

# Files older versions saved settings in. Their values become the starting values the first time the table is made.
OLD_CAMERA_SETTINGS_FILE = '/home/ubuntu/.config/clawpi/camera_settings.json'
OLD_PIPER_VOICE_FILE = '/home/ubuntu/.config/clawpi/piper_voice'

def setting(key, type, datatype, default, label, min=None, max=None, step=None, choices=None, description=None):
    return {'key': key, 'type': type, 'datatype': datatype, 'default_value': default, 'label': label, 'min': min,
            'max': max, 'step': step, 'choices': choices, 'description': description}

# The settings, in the order they appear on the config page.
DEFAULTS = [
    # Picture and frame rate (the camera's own controls, set with v4l2-ctl)
    setting('camera.auto_exposure', 'interface', 'bool', True, 'Auto exposure',
            description='The exposure follows the light: as bright as it can be while keeping the minimum frame rate'),
    setting('camera.min_fps', 'interface', 'float', 12, 'Minimum frame rate (auto exposure)', 5, 22, 1,
            description='Auto exposure never lengthens the exposure past this frame rate. Lower = brighter in dim light'),
    setting('camera.exposure_ms', 'interface', 'float', 20, 'Exposure (ms)', 5, 160, 5,
            description='Used when auto exposure is off. Shorter = faster frame rate, darker picture'),
    setting('camera.gamma', 'interface', 'int', 67, 'Gamma (brightens shadows)', 1, 500, 1),
    setting('camera.brightness', 'interface', 'int', 0, 'Brightness', -128, 127, 1),

    # Voice agent
    setting('voice.volume', 'interface', 'int', None, 'Speaker volume (%)', 0, 100, 5,
            description='Empty until first read from the speaker'),
    setting('voice.piper_voice', 'interface', 'text', 'en_US-ryan-medium', 'Piper voice'),
    setting('voice.min_command_level', 'interface', 'int', 450, 'Quietest command', 0, 3000, 50,
            description='Speech quieter than this is ignored (background chatter). Quiet room ~220, normal speech ~600-1000'),

    # Detectors: '<detector>.<attribute>' is set straight onto CAMERA.detectors['<detector>']
    setting('detection.expire_time', 'detector', 'float', 1.0, 'Keep detections for (s)', 0, 5, 0.1,
            description='A detection stays this long after it was last seen, so it does not flicker'),
    setting('detect_line.max_segments', 'detector', 'int', 10, 'Line: Maximum number of lines to detect', 0, 30, 1,
            description='Most straight lines reported, longest first (0 = no limit)'),
    setting('detect_line.min_segment', 'detector', 'float', 0.2, 'Line: Minimum line length', 0.05, 1.0, 0.05,
            description='As a fraction of the picture height (1.0 = 480 px). Shorter lines are ignored'),
    setting('detect_line.max_segment', 'detector', 'float', 2.0, 'Line: Maximum line length', 0.1, 2.0, 0.05,
            description='As a fraction of the picture height. Longer lines are ignored (2.0 = no limit)'),
    setting('detect_line.segment_gap', 'detector', 'int', 6, 'Line: gap bridged (px)', 0, 50, 1,
            description='Largest gap joined up within one line. Bigger joins broken tape, but also joins up textures'),
    setting('detect_line.segment_votes', 'detector', 'int', 60, 'Line: line strength', 10, 200, 5,
            description='Edge points a line needs to count. Higher = fewer, stronger lines'),
    setting('detect_line.crossing_angle', 'detector', 'int', 30, 'Line: crossing angle (degrees)', 5, 90, 5,
            description='Two lines must differ by at least this angle to count as an intersection'),
    setting('detect_line.crossing_reach', 'detector', 'int', 25, 'Line: crossing reach (px)', 0, 100, 5,
            description='How far a line may stop short of another and still count as crossing it (T-junctions, tape width)'),
    setting('detect_colour.min_area', 'detector', 'int', 800, 'Colour: smallest area (pixels)', 100, 5000, 50,
            description='Patches of colour smaller than this are ignored'),
    setting('detect_object.confidence_level', 'detector', 'float', 0.5, 'Object: confidence', 0.1, 0.95, 0.05,
            description='Lowest score (0-1) to report an object'),
    setting('detect_face.confidence_level', 'detector', 'float', 0.5, 'Face: confidence', 0.1, 0.95, 0.05,
            description='Lowest score (0-1) to count as a face'),
    setting('detect_hand.confidence_level', 'detector', 'float', 0.5, 'Hand: confidence', 0.1, 0.95, 0.05,
            description='Lowest score (0-1) to find a hand'),
    setting('detect_hand.gesture_confidence', 'detector', 'float', 0.6, 'Hand: gesture confidence', 0.1, 0.95, 0.05,
            description='Lowest score (0-1) to report a hand sign'),
    setting('detect_pose.confidence_level', 'detector', 'float', 0.5, 'Pose: confidence', 0.1, 0.95, 0.05,
            description='Lowest score (0-1) to find a person'),
    setting('detect_pose.visibility_threshold', 'detector', 'float', 0.5, 'Pose: landmark visibility', 0.1, 0.95, 0.05,
            description='Body points less visible than this are ignored'),
    setting('detect_expression.confidence_level', 'detector', 'float', 0.5, 'Expression: confidence', 0.1, 0.95, 0.05,
            description='Lowest score (0-1) to find a face'),
    setting('detect_expression.thresholds.smile', 'detector', 'float', 0.5, 'Expression: smile', 0, 1, 0.05),
    setting('detect_expression.thresholds.mouth_open', 'detector', 'float', 0.4, 'Expression: mouth open', 0, 1, 0.05),
    setting('detect_expression.thresholds.eye_closed', 'detector', 'float', 0.5, 'Expression: eye closed above', 0, 1, 0.05),
    setting('detect_expression.thresholds.eye_open', 'detector', 'float', 0.3, 'Expression: eye open below', 0, 1, 0.05),
    setting('detect_expression.thresholds.eyebrows_up', 'detector', 'float', 0.5, 'Expression: eyebrows up', 0, 1, 0.05),
    setting('detect_expression.thresholds.pucker', 'detector', 'float', 0.6, 'Expression: pucker', 0, 1, 0.05),
    setting('detect_expression.thresholds.head_turn', 'detector', 'float', 0.25, 'Expression: head turn', 0, 1, 0.05),

    # General
    setting('general.robot_name', 'general', 'text', 'Wally', 'Robot name',
            description='Used in the voice agent\'s personality ("Hello, I\'m Wally")'),
    setting('general.login_timeout', 'general', 'int', 60, 'Login timeout (s)', 15, 600, 5,
            description='A browser that goes quiet this long is logged out, freeing the robot for someone else'),
]

CREATE_TABLE = """
CREATE TABLE IF NOT EXISTS config (
   key           TEXT PRIMARY KEY NOT NULL,
   type          TEXT NOT NULL CHECK (type IN ('interface','detector','general')),
   datatype      TEXT NOT NULL DEFAULT 'float' CHECK (datatype IN ('int','float','bool','text','choice')),
   value         TEXT NULL,
   default_value TEXT NULL,
   min           REAL NULL,
   max           REAL NULL,
   step          REAL NULL,
   choices       TEXT NULL,
   label         TEXT NOT NULL,
   description   TEXT NULL,
   updated       DATE DEFAULT (datetime('now','localtime'))
)"""

# Adds missing settings, and refreshes each one's limits and labels from DEFAULTS. The value is never touched.
UPSERT = """
INSERT INTO config (key, type, datatype, value, default_value, min, max, step, choices, label, description)
VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
ON CONFLICT(key) DO UPDATE SET type=excluded.type, datatype=excluded.datatype, default_value=excluded.default_value,
    min=excluded.min, max=excluded.max, step=excluded.step, choices=excluded.choices, label=excluded.label,
    description=excluded.description"""


def to_text(value):
    """How a value is stored in the value column (None stays NULL)."""
    if value is None:
        return None
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)

def from_text(text, datatype):
    """Converts a stored value back to its datatype. Raises ValueError if it can't."""
    if text is None:
        return None
    if datatype == 'bool':
        if isinstance(text, bool):
            return text
        lowered = str(text).strip().lower()
        if lowered in ('true', '1', 'on', 'yes'):
            return True
        if lowered in ('false', '0', 'off', 'no', ''):
            return False
        raise ValueError(f"{text!r} is not true or false")
    if datatype == 'int':
        return int(round(float(text)))
    if datatype == 'float':
        return float(text)
    return str(text)


class Config:

    def __init__(self, database):
        """
        Args:
            database (Database): The app's database (interfaces/databaseinterface.py).
        """
        self.database = database
        self.logger = get_logger('Config') # logs/config.log
        self._rows = {}       # key -> row dict, with 'value' already converted to its datatype
        self._lock = threading.Lock()
        self._listeners = []
        self.seed()

    #-------------------------------------------
    def seed(self):
        """Makes the table if it is missing, adds any setting in DEFAULTS it doesn't have, then loads it all."""
        self.database.ModifyQuery(CREATE_TABLE)
        existing = {row['key'] for row in self.database.ViewQuery("SELECT key FROM config")}
        old_values = self._old_file_values()
        for s in DEFAULTS:
            first_value = old_values.get(s['key'], s['default_value']) # only used when the row is new
            choices = json.dumps(s['choices']) if s['choices'] is not None else None
            self.database.ModifyQuery(UPSERT, (s['key'], s['type'], s['datatype'], to_text(first_value),
                                               to_text(s['default_value']), s['min'], s['max'], s['step'], choices,
                                               s['label'], s['description']))
            if s['key'] not in existing:
                self.logger.info(f"new setting {s['key']} = {first_value!r}")
        self.reload()

    def _old_file_values(self):
        """The camera settings and Piper voice older versions saved in files, as config keys."""
        values = {}
        try:
            with open(OLD_CAMERA_SETTINGS_FILE) as f:
                saved = json.load(f)
            for name in ('auto_exposure', 'exposure_ms', 'gamma', 'brightness', 'min_fps'):
                if name in saved:
                    values['camera.' + name] = saved[name]
        except (OSError, ValueError):
            pass
        try:
            with open(OLD_PIPER_VOICE_FILE) as f:
                name = f.read().strip()
            if name:
                values['voice.piper_voice'] = name
        except OSError:
            pass
        return values

    def reload(self):
        """Reads every setting from the database into memory."""
        rows = {}
        order = {s['key']: i for i, s in enumerate(DEFAULTS)}
        for row in self.database.ViewQuery("SELECT * FROM config"):
            try:
                row['value'] = from_text(row['value'], row['datatype'])
                row['default_value'] = from_text(row['default_value'], row['datatype'])
            except ValueError:
                self.logger.warning(f"{row['key']}: stored value {row['value']!r} is not a {row['datatype']}, using the default")
                row['value'] = from_text(row['default_value'], row['datatype'])
            row['choices'] = json.loads(row['choices']) if row['choices'] else None
            row['order'] = order.get(row['key'], len(order))
            rows[row['key']] = row
        with self._lock:
            self._rows = rows

    #-------------------------------------------
    def get(self, key, default=None):
        """
        A setting's value, converted to its datatype. A setting with no value (NULL) gives its default_value.

        Args:
            key (str): e.g. 'camera.gamma'.
            default: Returned if there is no such setting.
        """
        row = self._rows.get(key)
        if row is None:
            return default
        return row['value'] if row['value'] is not None else row['default_value']

    def is_set(self, key):
        """False if the setting has no value yet (e.g. voice.volume before it is first read from the speaker)."""
        row = self._rows.get(key)
        return row is not None and row['value'] is not None

    def get_prefix(self, prefix):
        """Every setting whose key starts with prefix, e.g. get_prefix('camera.') -> {'camera.gamma': 200, ...}"""
        return {key: self.get(key) for key in self._rows if key.startswith(prefix)}

    def all(self, type=None):
        """Every setting as a dict (for the config page), in DEFAULTS order. type limits it to one type."""
        rows = [dict(row) for row in self._rows.values() if type is None or row['type'] == type]
        return sorted(rows, key=lambda row: (row['order'], row['key']))

    def check(self, key, value):
        """
        Converts value to the setting's datatype and keeps it within min/max and choices.

        Returns:
            The value as it would be stored.
        Raises:
            KeyError: no such setting. ValueError: the value is the wrong kind.
        """
        row = self._rows[key]
        value = from_text(value, row['datatype'])
        if value is None:
            raise ValueError(f"{key} needs a value")
        if row['datatype'] in ('int', 'float'):
            if row['min'] is not None:
                value = max(row['min'], value)
            if row['max'] is not None:
                value = min(row['max'], value)
            value = int(round(value)) if row['datatype'] == 'int' else round(float(value), 4)
        if row['datatype'] == 'choice' and row['choices'] and value not in row['choices']:
            raise ValueError(f"{key} must be one of {', '.join(map(str, row['choices']))}")
        if row['datatype'] == 'text':
            value = value.strip()[:200]
        return value

    def set(self, key, value, notify=True):
        """
        Changes one setting: checks it, saves it in the database and tells the listeners.

        Returns:
            The value stored (after clamping).
        """
        return self.set_many({key: value}, notify=notify)[key]

    def set_many(self, changes, notify=True):
        """
        Changes several settings at once. Listeners are told once, with all of them (e.g. the four camera settings
        from the Fast button are applied to the camera together).

        Args:
            changes (dict): key -> value.
            notify (bool, optional): False saves without telling the listeners.

        Returns:
            dict: key -> value stored.
        Raises:
            KeyError or ValueError (see check()) - nothing is saved if any value is wrong.
        """
        checked = {key: self.check(key, value) for key, value in changes.items()}
        for key, value in checked.items():
            if not self.database.ModifyQuery("UPDATE config SET value=?, updated=datetime('now','localtime') WHERE key=?",
                                             (to_text(value), key)):
                raise ValueError(f"{key} could not be saved")
            with self._lock:
                self._rows[key]['value'] = value
        self.logger.info(f"set {checked}")
        if notify:
            self._notify(checked)
        return checked

    def reset(self, key=None, type=None):
        """Puts one setting (key) or every setting of a type back to its default. Returns {key: value}."""
        keys = [key] if key else [row['key'] for row in self.all(type)]
        changes = {k: self._rows[k]['default_value'] for k in keys if self._rows[k]['default_value'] is not None}
        return self.set_many(changes) if changes else {}

    #-------------------------------------------
    def on_change(self, callback):
        """callback(changes) is called after every change, with {key: new value}. Returns the callback."""
        self._listeners.append(callback)
        return callback

    def remove_listener(self, callback):
        if callback in self._listeners:
            self._listeners.remove(callback)

    def _notify(self, changes):
        for callback in list(self._listeners):
            try:
                callback(dict(changes))
            except Exception as e:
                self.logger.error(f"listener {callback} failed for {changes}: {e}")
