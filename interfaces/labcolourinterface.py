#----------------------------------------------------------------------------
# The LAB colour ranges used by colour and line detection, and the tools the Colour Calibration card (config page)
# uses to change them.
#
# The ranges live in Hiwonder's lab_tool file (LAB_CONFIG_PATH), so one calibration works for this app, Hiwonder's
# lab_tool and their own programs. Each colour is {'min': [L, a, b], 'max': [L, a, b]}, every number 0-255
# (OpenCV's LAB: L = lightness, a = green (low) to red (high), b = blue (low) to yellow (high)).
#
# The camera keeps its own copy (CAMERA.lab_colours). The card changes that copy straight away, and save_lab_colours()
# writes it to the file. A dated backup of the file is kept before every save.
#----------------------------------------------------------------------------
import os, re, shutil, sys, time

import cv2
import numpy as np
import yaml

sys.path.append(os.path.abspath(os.path.dirname(__file__)))
from loggerinterface import get_logger

LAB_CONFIG_PATH = '/home/ubuntu/software/lab_tool/lab_config.yaml'
LAB_CAMERA_TYPE = 'Mono' # the table for a normal (USB) camera; 'Stereo' is the one for the ascamera depth camera
BACKUP_PREFIX = 'lab_config.yaml.bak-'   # backups sit next to the file: lab_config.yaml.bak-20261216-101500
MAX_BACKUPS = 10
NAME_PATTERN = re.compile(r'^[a-z][a-z0-9_]{0,19}$') # colour names: lower case, digits and _, e.g. dark_green

# Mask preview: the same steps as the colour detector (detect_colour.py) on a frame this size
PREVIEW_SIZE = (320, 240)
KERNEL = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))

logger = get_logger('Camera.LabColours') # logs/camera.log


#---THE FILE------------------------------------------------------------------
def load_lab_colours(path=LAB_CONFIG_PATH, camera_type=LAB_CAMERA_TYPE):
    """
    Reads the colour ranges from the file.

    Returns:
        dict: name -> {'min': [L, a, b], 'max': [L, a, b]}. Raises OSError / KeyError / yaml.YAMLError if the
              file is missing or wrong.
    """
    with open(path, 'r', encoding='utf-8') as f:
        table = yaml.safe_load(f)['lab'][camera_type]
    return {name: {'min': [int(v) for v in r['min']], 'max': [int(v) for v in r['max']]} for name, r in table.items()}

def check_range(lab_min, lab_max):
    """Checks and tidies one range: three whole numbers 0-255 each, min no bigger than max. Returns (min, max)."""
    try:
        lab_min = [int(round(float(v))) for v in lab_min]
        lab_max = [int(round(float(v))) for v in lab_max]
    except (TypeError, ValueError):
        raise ValueError('L, a and b must be numbers')
    if len(lab_min) != 3 or len(lab_max) != 3:
        raise ValueError('a range needs three values (L, a, b) for min and for max')
    lab_min = [max(0, min(255, v)) for v in lab_min]
    lab_max = [max(0, min(255, v)) for v in lab_max]
    if any(lo > hi for lo, hi in zip(lab_min, lab_max)):
        raise ValueError('each minimum must be no bigger than its maximum')
    return lab_min, lab_max

def check_name(name):
    name = str(name or '').strip().lower().replace(' ', '_')
    if not NAME_PATTERN.match(name):
        raise ValueError('a colour name is a lower case letter, then letters, digits or _ (at most 20)')
    return name

def save_lab_colours(colours, path=LAB_CONFIG_PATH, camera_type=LAB_CAMERA_TYPE):
    """
    Writes the colour ranges to the file, after keeping a dated backup of it. Only this camera type's table is
    replaced: everything else in the file (e.g. the 'Stereo' table) is kept. The file keeps its owner (it belongs to
    the ubuntu user; the app runs as root).

    Returns:
        str: The backup's file name, or None if there was no file to back up.
    """
    for name, r in colours.items():
        check_name(name)
        check_range(r['min'], r['max'])
    try:
        with open(path, 'r', encoding='utf-8') as f:
            document = yaml.safe_load(f) or {}
        owner = os.stat(path)
    except FileNotFoundError:
        document, owner = {}, None
    backup = make_backup(path) if owner else None
    document.setdefault('lab', {})[camera_type] = {name: {'min': list(r['min']), 'max': list(r['max'])}
                                                   for name, r in sorted(colours.items())}
    temp = path + '.saving'
    with open(temp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(document, f, default_flow_style=False)
    if owner:
        os.chown(temp, owner.st_uid, owner.st_gid)
        os.chmod(temp, owner.st_mode & 0o777)
    os.replace(temp, path) # all at once, so a reader never sees half a file
    logger.info(f"saved {len(colours)} colours to {path}" + (f" (backup {backup})" if backup else ''))
    return backup

def make_backup(path=LAB_CONFIG_PATH):
    """Copies the file to a dated backup next to it and keeps only the newest MAX_BACKUPS. Returns its name."""
    name = BACKUP_PREFIX + time.strftime('%Y%m%d-%H%M%S')
    target = os.path.join(os.path.dirname(path), name)
    shutil.copy2(path, target)
    owner = os.stat(path)
    os.chown(target, owner.st_uid, owner.st_gid)
    for old in list_backups(path)[MAX_BACKUPS:]:
        try:
            os.remove(os.path.join(os.path.dirname(path), old))
        except OSError:
            pass
    return name

def list_backups(path=LAB_CONFIG_PATH):
    """The backups' file names, newest first."""
    try:
        names = os.listdir(os.path.dirname(path))
    except OSError:
        return []
    return sorted((n for n in names if n.startswith(BACKUP_PREFIX)), reverse=True)

def load_backup(name, path=LAB_CONFIG_PATH, camera_type=LAB_CAMERA_TYPE):
    """Reads the colours from one backup (a name from list_backups()). Raises ValueError for an unknown name."""
    if name not in list_backups(path):
        raise ValueError(f'no backup called {name}')
    return load_lab_colours(os.path.join(os.path.dirname(path), name), camera_type)


#---CALIBRATION TOOLS----------------------------------------------------------
def to_lab(frame):
    """The frame in LAB, blurred, the way the colour detector sees it."""
    return cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2LAB), (5, 5), 5)

def sample_range(frame, x, y, radius=8, tolerance=20):
    """
    Works out a colour range from a spot in the picture: the spread of L, a and b around (x, y), widened by the
    tolerance. Lightness changes most with the lighting, so L is widened three times as much.

    Args:
        frame (numpy.ndarray): BGR picture.
        x, y (float): The spot, as fractions of the width and height (0-1).
        radius (int): Half the size of the square sampled, in pixels.
        tolerance (int): How much wider than the sampled colours the range is (0-100).

    Returns:
        tuple: (min [L, a, b], max [L, a, b]).
    """
    h, w = frame.shape[:2]
    cx, cy = int(max(0.0, min(1.0, x)) * (w - 1)), int(max(0.0, min(1.0, y)) * (h - 1))
    patch = to_lab(frame)[max(0, cy - radius):cy + radius + 1, max(0, cx - radius):cx + radius + 1].reshape(-1, 3)
    low, high = np.percentile(patch, 5, axis=0), np.percentile(patch, 95, axis=0)
    widen = np.array([3 * tolerance, tolerance, tolerance])
    lab_min = np.clip(np.floor(low - widen), 0, 255).astype(int).tolist()
    lab_max = np.clip(np.ceil(high + widen), 0, 255).astype(int).tolist()
    return lab_min, lab_max

def mask_picture(frame, lab_range, view='mask'):
    """
    What the colour detector sees for one range, as a picture.

    Args:
        frame (numpy.ndarray): BGR picture.
        lab_range (dict): {'min': [L, a, b], 'max': [L, a, b]}, or None (nothing matches).
        view (str): 'mask' = white where the colour is found, black elsewhere. 'picture' = the picture, with
                    everything that isn't the colour greyed out.

    Returns:
        tuple: (BGR picture at PREVIEW_SIZE, fraction of the picture that matches 0-1).
    """
    small = cv2.resize(frame, PREVIEW_SIZE)
    if lab_range is None:
        mask = np.zeros(small.shape[:2], np.uint8)
    else:
        mask = cv2.inRange(to_lab(small), tuple(lab_range['min']), tuple(lab_range['max']))
        mask = cv2.dilate(cv2.erode(mask, KERNEL), KERNEL) # the detector's speckle removal
    if view == 'picture':
        grey = cv2.cvtColor(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR) // 3
        picture = np.where(mask[:, :, None] > 0, small, grey)
    else:
        picture = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    return picture, float(np.count_nonzero(mask)) / mask.size

def combined_mask_picture(frame, lab_ranges):
    """
    The colour detector's mask for several colours at once (white where any of them is found), for the
    Colour mask button above the camera view.

    Args:
        frame (numpy.ndarray): BGR picture.
        lab_ranges (list): {'min': [L, a, b], 'max': [L, a, b]} ranges. Empty = all black.

    Returns:
        numpy.ndarray: BGR black and white picture at PREVIEW_SIZE.
    """
    small = cv2.resize(frame, PREVIEW_SIZE)
    mask = np.zeros(small.shape[:2], np.uint8)
    if lab_ranges:
        lab = to_lab(small)
        for lab_range in lab_ranges:
            part = cv2.inRange(lab, tuple(lab_range['min']), tuple(lab_range['max']))
            mask |= cv2.dilate(cv2.erode(part, KERNEL), KERNEL) # the detector's speckle removal
    return cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
