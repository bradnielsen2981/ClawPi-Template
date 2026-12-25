# -*- coding: utf-8 -*-
#!/usr/bin/env python3
# Voice agent for the ClawPi's WonderEcho Pro AI voice box.
#
# The WonderEcho Pro plugs into USB and shows up as two things:
#   - a USB sound card (ALSA card 'Device'): its speaker and noise-cancelling microphone
#   - a CH340 serial port (/dev/ring_mic, 115200 baud): its own chip listens for the wake word
#     "Hello Hiwonder" and sends the 5 bytes AA 55 03 00 FB when it hears it
#     (other packets AA 55 xx yy FB are the chip's built-in command words)
# See https://wiki.hiwonder.com/projects/ClawPi/en/latest/docs/12.%20Large%20AI%20Model%20Course.html
#
# This does the same job as Hiwonder's voice nodes (vocal_detect -> agent_process -> llm_control -> tts_node)
# in one Python object, with no ROS needed for the voice side:
#
#   wake word (chip) -> record what is said -> speech to text -> understand the command -> do it -> speak the reply
#
# Each step can be chosen on the dashboard (or with set_llm_settings()) and has backups, so the agent still works
# without the internet:
#   Speech to text: Moonshine small (offline, default) | Moonshine tiny | OpenAI Whisper (key)  -> backup: Vosk
#   Understanding:  simple commands ("turn left", "stop") are done straight away by the keyword matcher;
#                   everything else goes to the chosen language model, which answers with a plan (what to say, a
#                   face to show and the commands to do one after another): OpenRouter (free models, key) |
#                   OpenAI (key) | Ollama (on the robot)                                       -> backup: keywords
#                   What it is told is in prompts/voice_agent.md, with the camera detections and what the robot
#                   is doing, so it can answer "what can you see?" straight away.
#                   A newer command replaces an older one still waiting for the language model, and a newer
#                   action also cuts short the older command's steps (a question doesn't).
#   Text to speech: Piper (offline, default) | OpenAI voice (key)    -> espeak-ng (offline) -> printed text
#   "Stop" is listened for all the time (with Vosk) while listening is on, and stops the robot while it is busy,
#   without "Hello Hiwonder" first.
# The settings and API keys are saved in secrets/llm_settings.json (the secrets/ folder is in .gitignore).
# Sounds and music play with aplay/ffmpeg (no pygame needed).
#
# Quick start:
#   VOICE = VoiceAgentInterface(robot=ROBOT)   # robot is optional (a ClawPi or RobotInterface)
#   VOICE.set_llm_settings(provider='openrouter', api_key="sk-or-...")   # optional, see set_llm_settings()
#   VOICE.say("Hello")
#   VOICE.start_listening()                    # say "Hello Hiwonder", then a command like "move forward two seconds"
#   ...
#   VOICE.stop()

import os, sys, re, io, json, contextlib, time, math, wave, queue, base64, signal, shutil, inspect, logging, threading, subprocess, tempfile
from collections import deque
from datetime import datetime

import numpy as np

sys.path.append(os.path.abspath(os.path.dirname(__file__)))
from loggerinterface import get_logger
from codefinder import describe_function

# --- WonderEcho Pro hardware ---------------------------------------------------------------
ALSA_DEVICE = 'plughw:CARD=Device,DEV=0'   # The WonderEcho's sound card (speaker and microphone)
MIXER_CARD = 'Device'                      # For volume: amixer -c Device sset Speaker 80%
MIXER_CONTROL = 'Speaker'
SERIAL_PORT = '/dev/ring_mic'              # The WonderEcho's CH340 serial port (wake word / command words)
SERIAL_BAUD = 115200
WAKE_PACKET = (0x03, 0x00)                 # AA 55 03 00 FB: "Hello Hiwonder" heard
SLEEP_PACKET = (0x02, 0x00)                # AA 55 02 00 FB: the chip went back to sleep
MIC_RATE = 16000                           # Microphone recording: 16 kHz, mono, 16 bit
CHUNK = 480                                # Samples per microphone chunk (30 ms)
# How loud a sentence must be to count as a command, so background chatter is ignored (same scale as chunk_level
# and the Voice Agent card's Mic bar, where 1500 fills it). The WonderEcho mic is quiet even at full capture gain:
# measured 2026-12-17, a quiet room is ~220 (max ~330) and normal speech near the robot ~600-1000.
# Every sentence's level is logged in logs/voice.log: set this between the two. 0 accepts everything.
MIN_COMMAND_LEVEL = 450
OWN_VOICE_ECHO = 0.6  # seconds to keep ignoring the microphone after the robot stops talking (echo, sound still arriving)
SPEECH_START_LEVEL = 350  # recording starts above this, or twice the room's loudness if that is more

# The chip's built-in command words (from Hiwonder's "Command Words and Response Protocol List").
# Fill in names here as you find the codes (each one is printed when heard): {(0x01, 0x00): 'forward', ...}
CHIP_COMMANDS = {}

# Hiwonder's English prompt sounds ("I'm here", a "dong", ...)
HIWONDER_AUDIO = '/home/ubuntu/ros2_ws/src/large_models/large_models/large_models/resources/audio/en'
HIWONDER_CONFIG = '/home/ubuntu/ros2_ws/src/large_models/large_models/large_models/config.py'
WAKE_SOUND = os.path.join(HIWONDER_AUDIO, 'wakeup.wav')      # "I'm here"
HEARD_SOUND = os.path.join(HIWONDER_AUDIO, 'dong.wav')       # Finished listening
NO_VOICE_SOUND = os.path.join(HIWONDER_AUDIO, 'no_voice.wav') # Didn't hear anything
WAKE_PHRASE = "I'm here."                   # Said in the Piper voice after "Hello Hiwonder" (WAKE_SOUND if no Piper)
NO_VOICE_PHRASE = "Sorry, I didn't hear anything."  # Said when nothing is heard after the wake word

# --- Language models, API keys and settings -----------------------------------------------------
# Chosen on the dashboard and saved with the API keys in secrets/llm_settings.json. The secrets/ folder is in
# .gitignore, so the keys never end up in git. Never put a key in the code.
PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SETTINGS_FILE = os.path.join(PROJECT_DIR, 'secrets', 'llm_settings.json')
OLD_API_KEY_FILE = '/home/ubuntu/.config/clawpi/openai_api_key'  # Where older versions saved an OpenAI key
OPENAI_BASE_URL = 'https://api.openai.com/v1'
OPENROUTER_BASE_URL = 'https://openrouter.ai/api/v1'
OLLAMA_URL = 'http://localhost:11434/v1'   # Ollama's OpenAI-style endpoint
OLLAMA_MODEL = 'qwen3:1.7b'                # Hiwonder's suggested offline model
LLM_MODEL = 'gpt-4o-mini'      # OpenAI chat model that understands commands (same default as Hiwonder's config.py)
VISION_MODEL = 'gpt-4o'        # OpenAI model that answers questions about the camera picture
# The language models the agent can use. 'openrouter/free' picks one of OpenRouter's free models each time.
LLM_PROVIDERS = {
    'openrouter': {'name': 'OpenRouter', 'base_url': OPENROUTER_BASE_URL, 'model': 'openrouter/free',
                   'models': ['openrouter/free'], 'needs_key': True, 'key_url': 'https://openrouter.ai/keys'},
    'openai': {'name': 'OpenAI', 'base_url': OPENAI_BASE_URL, 'model': LLM_MODEL, 'models': [LLM_MODEL, 'gpt-4o'],
               'needs_key': True, 'key_url': 'https://platform.openai.com/api-keys'},
    'ollama': {'name': 'Ollama (on the robot)', 'base_url': OLLAMA_URL, 'model': OLLAMA_MODEL,
               'models': [OLLAMA_MODEL], 'needs_key': False},
    'keywords': {'name': 'Keywords only (offline)', 'model': '', 'models': [], 'needs_key': False},
}
STT_ENGINES = {'moonshine-small': 'Moonshine small (offline, most accurate)',
               'moonshine-tiny': 'Moonshine tiny (offline, fastest)',
               'openai': 'OpenAI Whisper (needs an OpenAI key)',
               'vosk': 'Vosk (offline, older)'}
VOICE_ENGINES = {'piper': 'Piper (offline)', 'openai': 'OpenAI voice (needs an OpenAI key)'}
TTS_MODEL = 'tts-1'
TTS_VOICE = 'onyx'
STT_MODEL = 'whisper-1'
# "drive left/right": the same curve as the dashboard's Drive buttons (robot.DRIVE_SPEED and robot.TURN_SPEED, or
# these if the robot has none)
DRIVE_SPEED = 0.15        # m/s forward
DRIVE_TURN_SPEED = 0.5    # rad/s
DEFAULT_LOOK_FOR_COLOURS = ['red', 'green', 'blue']  # "look for colours" with no colour named
LLM_TIMEOUT = 8                # Seconds to wait for a language model before falling back to keywords (no retry)

# --- Offline models (used when they are installed) -----------------------------------------------
# Moonshine speech to text: pip install moonshine-voice (keep numpy==1.24.4). The models download here the first
# time they are used (small ~120 MB, tiny ~30 MB).
MOONSHINE_DIR = '/home/ubuntu/.local/share/moonshine'
PIPER_DIR = '/home/ubuntu/.local/share/piper'   # Piper voice files (.onnx + .onnx.json). More voices:
#   python3 -m piper.download_voices --download-dir /home/ubuntu/.local/share/piper en_US-lessac-medium
#   (all the voices: https://huggingface.co/rhasspy/piper-voices)
PIPER_VOICE = os.path.join(PIPER_DIR, 'en_US-ryan-medium.onnx')  # The voice used until another is chosen
PIPER_VOICE_FILE = '/home/ubuntu/.config/clawpi/piper_voice'     # Remembers the chosen voice (set_piper_voice)
# What each voice sounds like, for the dashboard (the voice files only say the language and country)
PIPER_VOICE_NOTES = {
    'alan': 'British male', 'alba': 'Scottish female', 'cori': 'British female',
    'jenny_dioco': 'British female', 'northern_english_male': 'Northern English male',
    'southern_english_female': 'Southern English female', 'lessac': 'American female', 'ryan': 'American male',
}
VOSK_MODEL = '/home/ubuntu/.local/share/vosk/vosk-model-small-en-us-0.15'
# Always-on "stop": Vosk listens only for these words. The decoys are similar-sounding words that would otherwise be
# heard as "stop" (tested with 7 Piper voices: 55 of 56 stops caught; "stomp", "stuff", "shop" and "salt" can still
# set it off, which is why it only acts while the robot is busy).
STOP_WORDS = ['stop', 'halt', 'freeze']
STOP_DECOYS = ['what', 'can', 'you', 'see', 'move', 'forward', 'turn', 'left', 'right', 'go', 'hello', 'hi', 'wonder',
               'now', 'okay', 'it', 'the', 'robot', 'please', 'all', 'two', 'seconds', 'of', 'up', 'down', 'talk',
               'tell', 'me', 'a', 'story', 'ball', 'there', 'is', 'that', 'start', 'step', 'back', 'stay', 'stand',
               'stack']
ESPEAK_VOICE = 'en-gb'

ROBOT_NAME = 'Wally'
# What the language models are told is in these files, so it is easy to read and change (see prompts/README.md)
PROMPTS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'prompts')
VOICE_PROMPT = 'voice_agent.md'                        # every command that goes to the language model
DESCRIBE_PICTURE_PROMPT = 'describe_view_picture.md'   # describe_view with the camera picture (GPT vision)
DESCRIBE_DETECTIONS_PROMPT = 'describe_view_detections.md'  # describe_view with only the detection data
MAX_PLAN_STEPS = 10            # The most steps the language model's plan may have

# Commands that only find something out or change the face. A plan made only of these doesn't interrupt the robot:
# asking "what's your battery?" while it drives lets it carry on. Any other command is an action, and an action
# cuts short the steps of an older command that are still going (see process_text).
INFO_COMMANDS = {'status', 'battery', 'tell_time', 'greet', 'describe_view', 'show_emotion'}
# The ones whose answer is said after the language model's reply (it can't know the answer when it plans)
ANSWER_COMMANDS = {'status', 'battery', 'tell_time', 'describe_view'}

def load_prompt(file, **values):
    """
    Reads a prompt from the prompts folder and fills in its {words}, e.g. load_prompt('voice_agent.md', name='Wally').
    It is read again every time, so a change to the file works straight away. Other curly brackets (like the JSON
    example in voice_agent.md) are left alone.
    """
    with open(os.path.join(PROMPTS_DIR, file), encoding='utf-8') as f:
        text = f.read()
    for key, value in values.items():
        text = text.replace('{' + key + '}', str(value))
    return text.strip()

def parse_plan(text):
    """
    The language model's answer as a plan: {'reply': str, 'emotion': str or None, 'steps': [(command, arguments)]}.
    The JSON may be wrapped in thinking tags or a ```json block. Raises ValueError if there is no JSON object in it.
    """
    text = re.sub(r'<think>.*?</think>', '', text or '', flags=re.DOTALL)
    start, end = text.find('{'), text.rfind('}')
    if start < 0 or end < start:
        raise ValueError("the answer has no JSON plan in it")
    try:
        data = json.loads(text[start:end + 1])
    except json.JSONDecodeError as e:
        raise ValueError(f"the plan isn't valid JSON: {e}")
    if not isinstance(data, dict):
        raise ValueError("the plan isn't a JSON object")
    steps = []
    for step in data.get('steps') or []:
        if isinstance(step, str):
            step = {'command': step}
        if not isinstance(step, dict):
            continue
        name = step.get('command') or step.get('name')
        arguments = step.get('arguments') or step.get('args') or {}
        if isinstance(name, str) and name:
            steps.append((name, arguments if isinstance(arguments, dict) else {}))
    emotion = data.get('emotion')
    return {'reply': clean_reply(str(data.get('reply') or '')),
            'emotion': emotion if isinstance(emotion, str) and emotion.lower() not in ('', 'none', 'null') else None,
            'steps': steps[:MAX_PLAN_STEPS]}

NUMBER_WORDS = {'a': 1, 'an': 1, 'one': 1, 'two': 2, 'three': 3, 'four': 4, 'five': 5, 'six': 6, 'seven': 7,
                'eight': 8, 'nine': 9, 'ten': 10, 'half': 0.5, 'twenty': 20, 'thirty': 30, 'forty': 40,
                'forty five': 45, 'fifty': 50, 'sixty': 60, 'ninety': 90, 'a hundred': 100, 'one hundred': 100,
                'one hundred and eighty': 180, 'a hundred and eighty': 180, 'two hundred and seventy': 270,
                'three hundred and sixty': 360}


# What each camera detector reports, told to the language model along with its cleaned-up JSON (clean_detections)
DETECTOR_NOTES = {
    'detect_object': "YOLO object detection. 'targets' are the objects recognised, with 'class' (what it is) and 'score' (confidence 0-1).",
    'detect_face': "MediaPipe face detection. 'faces' are the faces found, biggest (usually nearest) first, with 'score' (confidence 0-1).",
    'detect_pose': "MediaPipe body pose. 'people' are the people found, nearest first, with 'gestures' (e.g. left_arm_up, arms_out, fallen); "
                   "left and right in gestures are the person's own left and right.",
    'detect_hand': "MediaPipe hands. 'hands' are the hands found, nearest first, with 'side' (the person's own left or right hand), "
                   "'gesture' (open_palm, fist, pointing_up, thumbs_up, thumbs_down, victory or i_love_you), 'fingers' (the fingers "
                   "stretched out) and 'pinch' (thumb to index finger, 0 = touching, 1 = wide open).",
    'detect_expression': "MediaPipe face expressions. 'faces' are the faces found, nearest first, with 'expressions' (smile, mouth_open, "
                         "eyes_closed, left_wink, right_wink, eyebrows_up, pucker, head_left, head_right); left and right are the "
                         "person's own left and right.",
    'detect_colour': "Colour blobs: one entry per colour it is looking for that it can see.",
    'detect_line': "Lines in the camera picture (not the line sensors under the robot). 'angle' is the line's direction in degrees (+ = turning left, - = turning right), 'offset' is pixels "
                   "from the picture's centre (- = left), 'crossing' is a junction ahead.",
    'detect_depth': "Depth camera. 'nearest' is the distance to the nearest obstacle and 'zones' the nearest in each part of the picture, in mm.",
}
# Detection fields that are noise to a language model (timestamps, body points, every line segment...)
DETECTION_NOISE = {'time', 'landmarks', 'segments', 'intersections', 'points', 'line', 'lines', 'corners', 'frame_size',
                   'largest', 'point', 'center', 'centre', 'area', 'size',
                   'keypoints', 'blendshapes'}

def clean_detections(detectors, data, width=640, height=480):
    """
    The detection data from the detectors that are on, cut down for a language model: noise is removed (see
    DETECTION_NOISE), each box ('rect') becomes 'position' (left / centre / right, top / middle / bottom) and
    'box_percent' (how much of the picture it covers: bigger is usually closer), numbers are rounded and long
    lists are cut to 10. New detectors are handled the same way without any extra code.

    Returns:
        dict: {'picture': {'width', 'height'}, 'detectors': {name: {'about': what it reports, 'data': cleaned data}}}
    """
    def position(cx, cy):
        across = 'left' if cx < width / 3 else 'right' if cx > width * 2 / 3 else 'centre'
        down = 'top' if cy < height / 3 else 'bottom' if cy > height * 2 / 3 else 'middle'
        return f"{down} {across}" if down != 'middle' else across

    def clean(value):
        if isinstance(value, dict):
            out = {}
            rect = value.get('rect')
            if isinstance(rect, (list, tuple)) and len(rect) >= 2:
                try:
                    if isinstance(rect[0], (list, tuple)):  # colour blobs: ((centre x, y), (width, height), angle)
                        (cx, cy), (w, h) = rect[0], rect[1]
                    else:                                   # [x, y, width, height] from the top left corner
                        x, y, w, h = rect[:4]
                        cx, cy = x + w / 2, y + h / 2
                    out['position'] = position(cx, cy)
                    out['box_percent'] = round(100 * abs(w * h) / (width * height), 1)
                except (TypeError, ValueError):
                    pass
            for key, item in value.items():
                if key in DETECTION_NOISE or key == 'rect':
                    continue
                out[key] = clean(item)
            return out
        if isinstance(value, (list, tuple)):
            return [clean(v) for v in value[:10]]
        if isinstance(value, float):
            return round(value, 2)
        return value

    return {'picture': {'width': width, 'height': height},
            'detectors': {name: {'about': DETECTOR_NOTES.get(name, f"The {name} camera detector."),
                                 'data': clean(data.get(name) or {'found': False})} for name in detectors}}

def describe_detections(detectors, data, width=640):
    """
    Turns the camera's detection data into short plain sentences, for a language model or to be read out.

    Args:
        detectors (list): The detectors that are on (CAMERA.get_detectors()).
        data (dict): CAMERA.get_detection_data().
        width (int, optional): Picture width in pixels, to say whether things are on the left, centre or right.

    Returns:
        list: One sentence per detector that is on, e.g. ['Object detector: a person on the left, about 1.2 m away.'].
              Empty if no detectors are on.
    """
    def where(x):
        return 'on the left' if x < width / 3 else 'on the right' if x > width * 2 / 3 else 'in the centre'

    def away(mm):
        if not mm:
            return ''
        return f" about {mm / 1000:.1f} metres away" if mm >= 1000 else f" about {round(mm / 10)} centimetres away"

    def listed(items):
        return items[0] if len(items) == 1 else ", ".join(items[:-1]) + " and " + items[-1]

    def nice(word):
        return str(word).replace('_', ' ')

    sentences = []
    for name in detectors:
        d = data.get(name) or {}
        try:
            if name == 'detect_object':
                things = []
                for t in sorted(d.get('targets', []), key=lambda t: -t.get('score', 0))[:8]:
                    x, y, w, h = t['rect']
                    things.append(f"a {nice(t['class'])} {where(x + w / 2)}{away(t.get('distance'))}")
                sentences.append("Object detector: " + (listed(things) + "." if things else "nothing recognised."))
            elif name == 'detect_face':
                faces = d.get('faces') or []
                if faces:
                    spots = [where(f['rect'][0] + f['rect'][2] / 2) for f in faces[:5]]
                    count = "one face" if len(faces) == 1 else f"{len(faces)} faces"
                    sentences.append(f"Face detector: {count}, {listed(spots)}.")
                else:
                    sentences.append("Face detector: no faces.")
            elif name == 'detect_pose':
                people = d.get('people') or []
                if people:
                    parts = []
                    for p in people[:4]:
                        text = f"a person {where(p['centre'][0])}{away(p.get('distance'))}"
                        if p.get('gestures'):
                            text += " (" + listed([nice(g) for g in p['gestures']]) + ")"
                        parts.append(text)
                    sentences.append("Pose detector: " + listed(parts) + ".")
                else:
                    sentences.append("Pose detector: no people.")
            elif name == 'detect_hand':
                hands = d.get('hands') or []
                if hands:
                    parts = []
                    for h in hands[:2]:
                        text = f"{'a ' + h['side'] if h.get('side') else 'a'} hand {where(h['centre'][0])}"
                        if h.get('gesture'):
                            text += f" ({nice(h['gesture'])})"
                        parts.append(text)
                    sentences.append("Hand detector: " + listed(parts) + ".")
                else:
                    sentences.append("Hand detector: no hands.")
            elif name == 'detect_expression':
                faces = d.get('faces') or []
                if faces:
                    f = faces[0]
                    text = f"a face {where(f['centre'][0])}"
                    if f.get('expressions'):
                        text += " (" + listed([nice(e) for e in f['expressions']]) + ")"
                    sentences.append("Expression detector: " + text + ".")
                else:
                    sentences.append("Expression detector: no faces.")
            elif name == 'detect_colour':
                blobs = []
                for colour, blob in d.items():
                    if isinstance(blob, dict) and blob.get('rect'):
                        centre = blob['rect'][0]  # ((x, y), (width, height), angle): x, y is the middle
                        blobs.append(f"something {colour} {where(centre[0])}{away(blob.get('distance'))}")
                sentences.append("Colour detector: " + (listed(blobs) + "." if blobs else "none of the colours it is looking for."))
            elif name == 'detect_line':
                if d.get('found') or d.get('angle') is not None:
                    angle = d.get('angle') or 0
                    side = "straight ahead" if abs(angle) < 10 else "curving to the left" if angle > 0 else "curving to the right"
                    text = f"a line on the floor, {side}"
                    if (d.get('crossing') or {}).get('found'):
                        text += ", with a crossing ahead"
                    sentences.append(f"Line detector: {text}.")
                else:
                    sentences.append("Line detector: no line.")
            elif name == 'detect_depth':
                if d.get('nearest'):
                    zones = d.get('zones') or {}
                    zone = min((z for z in zones if zones[z]), key=lambda z: zones[z], default=None)
                    spot = f" {'in the centre' if zone == 'centre' else 'on the ' + zone}" if zone else ""
                    sentences.append(f"Depth camera: the nearest obstacle is{spot}{away(d['nearest'])}.")
                else:
                    sentences.append("Depth camera: nothing close.")
            else:
                sentences.append(f"{nice(name)}: " + ("found something." if d.get('found') else "nothing found."))
        except Exception:
            sentences.append(f"{nice(name)}: " + ("found something." if d.get('found') else "nothing found."))
    return sentences

def has_program(name):
    """True if a command line program (e.g. 'espeak-ng') is installed."""
    return shutil.which(name) is not None

def wav_bytes(samples, rate=MIC_RATE):
    """Wraps raw 16 bit mono samples (bytes) in a WAV file (bytes)."""
    buffer = io.BytesIO()
    with wave.open(buffer, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(samples)
    return buffer.getvalue()

def chunk_level(chunk):
    """Loudness (RMS) of a chunk of 16 bit samples. Quiet room ~100-400, talking ~1000-5000, clap 8000+."""
    samples = np.frombuffer(chunk, dtype=np.int16).astype(np.float32)
    return float(np.sqrt(np.mean(samples * samples))) if samples.size else 0.0

def speech_level(audio):
    """How loud a recorded sentence is: the loudness of its loud parts (80th percentile of its 30 ms chunks),
    so pauses between words don't pull it down."""
    samples = np.frombuffer(audio, dtype=np.int16).astype(np.float32)
    if samples.size < CHUNK:
        return chunk_level(audio)
    chunks = samples[:samples.size // CHUNK * CHUNK].reshape(-1, CHUNK)
    return float(np.percentile(np.sqrt(np.mean(chunks * chunks, axis=1)), 80))

def boost_speech(samples, target=3000.0, max_gain=8.0):
    """Turns quiet speech up (16 bit samples, bytes) so its loud parts are about target, without clipping, so speech to
    text gets a clear signal from a quiet microphone. Never more than max_gain times, and never turned down."""
    level = speech_level(samples)
    audio = np.frombuffer(samples, dtype=np.int16).astype(np.float32)
    if not audio.size or level <= 0:
        return samples
    peak = float(np.abs(audio).max())
    gain = min(max_gain, target / level, 30000.0 / max(peak, 1.0))
    if gain <= 1.05:
        return samples
    return np.clip(audio * gain, -32768, 32767).astype(np.int16).tobytes()

def fix_misheard_numbers(text):
    """Speech to text often hears "two seconds" as "to seconds" or "too seconds": puts the "two" back."""
    return re.sub(r'\b(to|too)\s+(?=(seconds?|secs?|metres?|meters?|centimetres?|centimeters?|cm|degrees?)\b)',
                  'two ', text)

def clean_reply(text):
    """Makes a language model's reply fit to be spoken: no thinking tags, markdown or emoji."""
    text = re.sub(r'<think>.*?</think>', '', text or '', flags=re.DOTALL)
    text = re.sub(r'[*_#`~]+', '', text)
    text = re.sub(r'[\U0001F000-\U0001FFFF\u2600-\u27BF]', '', text)
    return re.sub(r'\s+', ' ', text).strip()

def normalise_command(text):
    """Lower case, without the punctuation Moonshine adds: "Turn left 90 degrees." -> "turn left 90 degrees"."""
    text = re.sub(r"[^\w\s'.-]", ' ', str(text).lower())
    text = re.sub(r'\.(?!\d)', ' ', text)  # full stops, but not decimal points
    return re.sub(r'\s+', ' ', text).strip()

def split_steps(text):
    """The separate steps in a command: "Move forward 2 seconds. Then turn around" -> ["move forward 2 seconds",
    "turn around"]. Splits at full stops (not decimal points), commas, "then" and "and then"."""
    parts = re.split(r"[.!?;,\n]+(?=\s|$)|\b(?:and |after that |next )?then\b", str(text).lower())
    steps = [re.sub(r'^and\b\s*', '', normalise_command(part)) for part in parts]  # "..., and move back"
    return [step for step in steps if step]

def parse_number(text, default=None):
    """First number in text, digits or words: '2.5 seconds' -> 2.5, 'two seconds' -> 2, 'half a metre' -> 0.5."""
    match = re.search(r'-?\d+(?:\.\d+)?', text)
    if match:
        return float(match.group())
    for words in sorted(NUMBER_WORDS, key=len, reverse=True):
        if re.search(rf'\b{words}\b', text):
            return float(NUMBER_WORDS[words])
    return default


#-------------------------------------------
# The microphone: one arecord process streaming 30 ms chunks, shared by everyone who wants to hear it.
# Only one program can open the sound card at a time, so the listening thread, record() and the dashboard's
# "Hear mic" stream all read from the same arecord. It runs while anyone is reading and stops when they all close.
class MicHub():
    def __init__(self, device=ALSA_DEVICE, rate=MIC_RATE):
        self.command = ['arecord', '-D', device, '-f', 'S16_LE', '-r', str(rate), '-c', '1', '-t', 'raw', '-q']
        self._lock = threading.Lock()
        self._readers = set()   # one queue of chunks per reader
        self._process = None

    def subscribe(self, max_seconds=10):
        """A new queue that gets every chunk from now on. A slow reader loses the oldest chunks past max_seconds."""
        chunks = queue.Queue(maxsize=max(1, int(max_seconds * MIC_RATE / CHUNK)))
        with self._lock:
            self._readers.add(chunks)
            if self._process is None or self._process.poll() is not None:
                self._process = subprocess.Popen(self.command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                threading.Thread(target=self._read_loop, args=(self._process,), daemon=True, name='mic-hub').start()
        return chunks

    def unsubscribe(self, chunks):
        with self._lock:
            self._readers.discard(chunks)
            process = self._process if not self._readers else None
            if process:
                self._process = None
        if process and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()

    def _read_loop(self, process):
        while True:
            chunk = process.stdout.read(CHUNK * 2) or b''
            with self._lock:
                readers = list(self._readers) if self._process is process else []
                if not chunk and self._process is process:
                    self._process = None  # the microphone stopped (unplugged or busy): tell the readers
            for chunks in readers:
                self._put(chunks, chunk)
            if not chunk or not readers:
                return

    @staticmethod
    def _put(chunks, chunk):
        while True:
            try:
                chunks.put_nowait(chunk)
                return
            except queue.Full:
                try:
                    chunks.get_nowait()  # drop the oldest
                except queue.Empty:
                    pass

MIC_HUB = MicHub()

class MicStream():
    """One reader of the shared microphone. Close it when finished."""
    def __init__(self, max_seconds=10):
        self._chunks = MIC_HUB.subscribe(max_seconds)
        self._closed = False

    def read(self):
        """The next 30 ms chunk (bytes), waiting for it. Empty if the microphone stopped."""
        if self._closed:
            return b''
        try:
            return self._chunks.get(timeout=5)
        except queue.Empty:
            return b''

    def flush(self):
        """Throws away audio that built up (e.g. while the robot was talking), so it isn't heard as speech."""
        try:
            while True:
                self._chunks.get_nowait()
        except queue.Empty:
            pass

    def close(self):
        if not self._closed:
            self._closed = True
            MIC_HUB.unsubscribe(self._chunks)


#-------------------------------------------
# The Voice Agent Object

# The reply when a spoken action is cut short (see _do)
INTERRUPTED = "I was interrupted before I finished."

class Superseded(Exception):
    """A newer command arrived, so the one being worked on is dropped (see process_text)."""


class VoiceAgentInterface():

    def __init__(self, robot=None, name=ROBOT_NAME, api_key=None, volume=None):
        """
        Sets up the voice agent. Nothing listens until start_listening() is called.

        Args:
            robot (ClawPi or RobotInterface, optional): The robot to control with voice commands. Without one the
                                                        agent still talks and understands, but can't move.
            name (str, optional): The robot's name, used in its personality.
            api_key (str, optional): An OpenAI API key. If None, the saved settings are used (see load_api_key()).
            volume (int, optional): Speaker volume 0-100. None leaves it as it is.
        """
        self.robot = robot
        self.name = name
        self.logger = get_logger('Voice') # logs/voice.log

        # Language model, speech to text and voice settings, with the API keys (see set_llm_settings)
        self.settings = {}
        self._clients = {}                # (base_url, key) -> OpenAI client, made when first needed
        self._settings_lock = threading.Lock()
        self.llm_timeout = LLM_TIMEOUT    # Seconds to wait for a language model (voice.llm_timeout); needed by load_api_key
        self.load_api_key(api_key)
        self._moonshine = {}              # 'moonshine-small' -> loaded Transcriber (see _get_moonshine)
        self._moonshine_lock = threading.Lock()
        self._vosk_lock = threading.Lock()
        self._stop_recogniser = None      # Vosk listening only for "stop" (see _check_stop_word)
        self._last_stop_word = 0.0

        # Speaking: say() queues text, one background thread speaks it in order
        self.speaker_on = True      # False: say() and play_sound() are silent (the words are still logged and printed)
        # Each kind of audio's own level, 0-100, on top of the speaker volume (voice.*_volume in the config table)
        self.voice_volume = self.sound_volume = self.music_volume = 100
        self._speech_queue = queue.Queue()
        self._speaking = threading.Event()
        self._sound_processes = []  # The aplay (and ffmpeg) processes playing right now
        self._sound_lock = threading.Lock()
        self.piper_voice = self._load_piper_choice()  # Which Piper voice to speak with (see set_piper_voice)
        self._piper = None                            # (path, loaded PiperVoice): kept so each sentence is quick
        self._piper_lock = threading.Lock()
        threading.Thread(target=self._speech_loop, daemon=True, name='voice-speech').start()

        # Listening
        self.listening = False
        self.wake_word = True             # True = wait for "Hello Hiwonder"; False = respond to any speech
        self.respond = True               # True = do the command and speak the reply; False = only report the text
        self.sound_level = 0.0            # Microphone loudness, updated while listening
        self.loud_threshold = 8000        # Loudness that counts as a loud sound (clap, bang)
        self.silence_seconds = 1.0        # Quiet time that ends a sentence (voice.silence_seconds in the config table)
        self.min_command_level = MIN_COMMAND_LEVEL  # quieter sentences are ignored (background chatter)
        self.max_record_seconds = 8.0
        self.start_timeout = 5.0          # Seconds to start talking after the wake word
        self.last_heard = ''              # The newest thing understood
        self.last_reply = ''
        self.last_chip_command = None     # The newest built-in command word code, e.g. (0x01, 0x00)
        self.history = deque(maxlen=20)   # [{'time', 'heard', 'reply', 'actions'}] newest last
        self.transcript = deque(maxlen=30) # Everything heard, as soon as it is heard: [{'n', 'time', 'heard', 'reply'}]
        self._heard_count = 0             # Numbers the transcript lines, so the dashboard knows which are new
        self.state = 'off'                # What the listening thread is doing (shown on the dashboard)
        self.on_wake = None               # Callbacks, see start_listening()
        self.on_heard = None
        self.on_loud_sound = None
        self.on_chip_command = None
        self._listen_thread = None
        self._serial = None
        self._wake_watching = False       # See start_wake_word_watch()
        self._wake_watch_thread = None
        self._action_lock = threading.Lock()  # held while a command's actions are carried out, one command at a time
        self.recording = False    # True while somebody is being recorded (the Hear part of the progress bar)
        self.progress = None      # Where the newest command has got to (see _begin_progress)
        self._doing_steps = False # True while a command with several steps is being carried out (see _run_steps)
        self._acting = False      # True while a command's actions are being carried out
        self._command_number = 0  # goes up with every command: only the newest is planned (see process_text)
        self._action_number = 0   # goes up with every command that acts: only the newest one's steps carry on
        self._number_lock = threading.Lock()
        self._conversation = deque(maxlen=12)  # Recent chat turns, so follow-up questions make sense

        # Commands the agent can carry out: name -> {'function', 'description', 'parameters'}
        self.commands = {}                # replaced, never changed in place: other threads may be reading it
        self._robot_commands = set()      # the ones made from the robot's behaviours and routines
        self._add_default_commands()

        self._vosk_model = None
        if volume is not None:
            self.set_volume(volume)
        self.logger.info(f"Voice agent ready: {self.describe_backends()}")

    #-------------------------------------------
    # Language models, API keys and settings
    def load_api_key(self, api_key=None):
        """
        Loads the settings saved in SETTINGS_FILE (language model, API keys, speech to text, voice).
        An OpenAI key is also found in the older places: the api_key given, the OPENAI_API_KEY environment
        variable, the file older versions saved, then Hiwonder's config.py (llm_api_key).

        Returns:
            bool: True if the chosen language model can be used (it has the key it needs).
        """
        settings = {'provider': None, 'models': {}, 'keys': {}, 'speech_to_text': 'moonshine-small',
                    'voice': 'piper', 'stop_word': True}
        try:
            with open(SETTINGS_FILE) as f:
                saved = json.load(f)
            settings.update({k: v for k, v in saved.items() if k in settings})
        except (OSError, ValueError):
            pass
        openai_key = api_key or settings['keys'].get('openai') or os.environ.get('OPENAI_API_KEY', '')
        if not openai_key and os.path.exists(OLD_API_KEY_FILE):
            with open(OLD_API_KEY_FILE) as f:
                openai_key = f.read().strip()
        if not openai_key and os.path.exists(HIWONDER_CONFIG):
            with open(HIWONDER_CONFIG) as f:
                match = re.search(r"^llm_api_key\s*=\s*['\"]([^'\"]+)['\"]", f.read(), re.MULTILINE)
            openai_key = match.group(1) if match else ''
        if openai_key:
            settings['keys']['openai'] = openai_key
        if api_key:
            settings['provider'] = 'openai'
        if settings['provider'] not in LLM_PROVIDERS:
            settings['provider'] = 'openai' if openai_key else 'keywords'
        if settings['speech_to_text'] not in STT_ENGINES:
            settings['speech_to_text'] = 'moonshine-small'
        if settings['voice'] not in VOICE_ENGINES:
            settings['voice'] = 'piper'
        with self._settings_lock:
            self.settings = settings
            self._clients = {}
        return self._chat_client()[0] is not None or settings['provider'] == 'keywords'

    @property
    def api_key(self):
        """The OpenAI API key (used for OpenAI's speech to text, voice and models), or None."""
        return self.settings.get('keys', {}).get('openai') or None

    def set_llm_settings(self, provider=None, model=None, api_key=None, speech_to_text=None, voice=None,
                         stop_word=None, save=True):
        """
        Chooses the language model and the speech engines. Leave a setting as None to keep it.

        Args:
            provider (str, optional): 'openrouter', 'openai', 'ollama' or 'keywords' (see LLM_PROVIDERS).
            model (str, optional): The model for that provider, e.g. 'openrouter/free' or 'gpt-4o-mini'.
                                   '' uses the provider's default.
            api_key (str, optional): The provider's API key ("sk-or-..." for OpenRouter, "sk-..." for OpenAI).
                                     '' removes the saved key.
            speech_to_text (str, optional): 'moonshine-small', 'moonshine-tiny', 'openai' or 'vosk'.
            voice (str, optional): 'piper' or 'openai'.
            stop_word (bool, optional): True listens for "stop" all the time while listening is on.
            save (bool, optional): True saves the settings and keys in SETTINGS_FILE (in .gitignore).

        Returns:
            dict: The settings now in use, without the keys (see get_llm_settings()).
        """
        with self._settings_lock:
            settings = json.loads(json.dumps(self.settings))  # a copy, so a bad value changes nothing
            if provider is not None:
                if provider not in LLM_PROVIDERS:
                    raise ValueError(f"Unknown language model provider {provider!r}")
                settings['provider'] = provider
            chosen = settings['provider']
            if model is not None:
                settings['models'][chosen] = str(model).strip() or LLM_PROVIDERS[chosen]['model']
            if api_key is not None:
                api_key = str(api_key).strip()
                if api_key:
                    settings['keys'][chosen] = api_key
                else:
                    settings['keys'].pop(chosen, None)
            if speech_to_text is not None:
                if speech_to_text not in STT_ENGINES:
                    raise ValueError(f"Unknown speech to text engine {speech_to_text!r}")
                settings['speech_to_text'] = speech_to_text
            if voice is not None:
                if voice not in VOICE_ENGINES:
                    raise ValueError(f"Unknown voice engine {voice!r}")
                settings['voice'] = voice
            if stop_word is not None:
                settings['stop_word'] = bool(stop_word)
            self.settings = settings
            self._clients = {}
            if save:
                self._save_settings()
        self.logger.info(f"settings: language model {chosen} {self._model_for(chosen)!r}, "
                         f"speech to text {settings['speech_to_text']}, voice {settings['voice']}, "
                         f"stop word {'on' if settings['stop_word'] else 'off'}")
        if settings['speech_to_text'].startswith('moonshine'):
            threading.Thread(target=self._get_moonshine, args=(settings['speech_to_text'],), daemon=True).start()
        return self.get_llm_settings()

    def _save_settings(self):
        """Writes the settings and keys to SETTINGS_FILE, readable only by the robot's user."""
        os.makedirs(os.path.dirname(SETTINGS_FILE), mode=0o700, exist_ok=True)
        old_umask = os.umask(0o077)
        try:
            with open(SETTINGS_FILE, 'w') as f:
                json.dump(self.settings, f, indent=2)
        finally:
            os.umask(old_umask)
        os.chmod(SETTINGS_FILE, 0o600)

    def get_llm_settings(self):
        """
        The settings and the choices, for the dashboard. The API keys are never included, only whether one is saved
        and its first and last few characters.

        Returns:
            dict: {'provider', 'model', 'providers', 'speech_to_text', 'speech_to_text_options', 'voice',
                   'voice_options', 'stop_word', 'backends'}
        """
        settings = self.settings
        def masked(key):
            return f"{key[:6]}...{key[-4:]}" if key and len(key) > 12 else ('saved' if key else '')
        providers = {name: {'name': info['name'], 'needs_key': info['needs_key'], 'key_url': info.get('key_url', ''),
                            'model': self._model_for(name), 'models': info['models'],
                            'key_saved': bool(settings['keys'].get(name)), 'key_hint': masked(settings['keys'].get(name))}
                     for name, info in LLM_PROVIDERS.items()}
        return {'provider': settings['provider'], 'model': self._model_for(settings['provider']),
                'providers': providers, 'speech_to_text': settings['speech_to_text'],
                'speech_to_text_options': STT_ENGINES, 'voice': settings['voice'], 'voice_options': VOICE_ENGINES,
                'stop_word': settings['stop_word'], 'backends': self.describe_backends()}

    def _model_for(self, provider):
        return self.settings.get('models', {}).get(provider) or LLM_PROVIDERS[provider]['model']

    def set_api_key(self, api_key, base_url=OPENAI_BASE_URL, llm_model=None, save=False):
        """
        Older way to set a key (still works): uses OpenRouter if base_url is OpenRouter's, otherwise OpenAI.
        See set_llm_settings().
        """
        provider = 'openrouter' if 'openrouter' in str(base_url) else 'openai'
        self.set_llm_settings(provider=provider, model=llm_model, api_key=api_key or '', save=save)

    def use_local_llm(self, model=OLLAMA_MODEL, url=OLLAMA_URL):
        """
        Understands commands with a model running on the robot through Ollama (https://ollama.com).

        Returns:
            bool: True if Ollama answered.
        """
        if not self._ollama_running(url):
            self.logger.warning(f"Ollama isn't running at {url}")
            return False
        LLM_PROVIDERS['ollama']['base_url'] = url
        self.set_llm_settings(provider='ollama', model=model, save=False)
        return True

    def _ollama_running(self, url=OLLAMA_URL):
        try:
            import requests
            return requests.get(url.replace('/v1', '/api/tags'), timeout=0.5).ok
        except Exception:
            return False

    def _client_for(self, base_url, key, timeout):
        """An OpenAI-style client for that service, made once and reused."""
        with self._settings_lock:
            client = self._clients.get((base_url, key))
            if client is None:
                from openai import OpenAI
                client = OpenAI(api_key=key, base_url=base_url, timeout=timeout, max_retries=1)
                self._clients[(base_url, key)] = client
            return client

    def _openai(self):
        """The OpenAI client (for Whisper, the OpenAI voice and OpenAI models), or None without an OpenAI key."""
        return self._client_for(OPENAI_BASE_URL, self.api_key, 30) if self.api_key else None

    def _chat_client(self):
        """(client, model) for the chosen language model, or (None, None) if it can't be used (keywords only)."""
        provider = self.settings.get('provider', 'keywords')
        info = LLM_PROVIDERS.get(provider, LLM_PROVIDERS['keywords'])
        if provider == 'keywords':
            return None, None
        key = self.settings['keys'].get(provider) if info['needs_key'] else 'ollama'
        if not key:
            return None, None
        if provider == 'ollama' and not self._ollama_running(info['base_url']):
            return None, None
        client = self._client_for(info['base_url'], key, 60 if provider == 'ollama' else self.llm_timeout)
        if provider != 'ollama':  # on a slow network, fall back to keywords after llm_timeout rather than trying again
            client = client.with_options(timeout=self.llm_timeout, max_retries=0)
        return client, self._model_for(provider)

    def test_llm(self):
        """
        Asks the chosen language model for a short hello, to check the key and model work.

        Returns:
            dict: {'ok', 'message', 'model', 'seconds'}
        """
        client, model = self._chat_client()
        provider = self.settings.get('provider')
        if client is None:
            if provider == 'keywords':
                return {'ok': False, 'message': 'Keywords only: no language model is used.'}
            if provider == 'ollama':
                return {'ok': False, 'message': "Ollama isn't running on the robot."}
            return {'ok': False, 'message': f"No API key saved for {LLM_PROVIDERS[provider]['name']}."}
        start = time.time()
        try:
            response = client.chat.completions.create(model=model, temperature=0.3, messages=[
                {'role': 'system', 'content': self._voice_prompt()},
                {'role': 'user', 'content': 'Say hello and tell me your name in one short sentence.'}],
                **self._json_format())
            content = response.choices[0].message.content
            try:
                reply = parse_plan(content)['reply']
            except ValueError: # it answered, but not with a plan: still worth knowing
                reply = f"(not a JSON plan) {clean_reply(content)}"
            return {'ok': True, 'message': reply or '(empty reply)', 'model': response.model,
                    'seconds': round(time.time() - start, 1)}
        except Exception as e:
            return {'ok': False, 'message': f"{type(e).__name__}: {str(e)[:200]}", 'seconds': round(time.time() - start, 1)}

    def describe_backends(self):
        """
        Which engine each step will use right now.

        Returns:
            dict: {'speech_to_text', 'understanding', 'voice'}, e.g. {'speech_to_text': 'moonshine-small', ...}
        """
        stt = self.settings.get('speech_to_text', 'moonshine-small')
        if stt == 'openai' and not self.api_key:
            stt = 'moonshine-small'
        if stt.startswith('moonshine') and not self._moonshine_available():
            stt = 'vosk'
        if stt == 'vosk' and not self._vosk_available():
            stt = 'none'
        provider = self.settings.get('provider', 'keywords')
        client, model = self._chat_client()
        brain = f"{provider} ({model})" if client else 'keywords'
        voice = self.settings.get('voice', 'piper')
        if voice == 'openai' and not self.api_key:
            voice = 'piper'
        if voice == 'piper' and not self._piper_available():
            voice = 'espeak-ng' if has_program('espeak-ng') else 'print'
        return {'speech_to_text': stt, 'understanding': brain, 'voice': voice}

    #-------------------------------------------
    # Speaker: sounds, music and volume
    def set_speaker(self, on):
        """
        Turns the voice and sounds on or off. Off stops anything being said or played, and say() and play_sound()
        stay silent until it is turned on again (what would have been said is still printed and logged).

        Args:
            on (bool): True to speak and play sounds.
        """
        self.speaker_on = bool(on)
        self.logger.info(f"voice and sound {'on' if self.speaker_on else 'off'}")
        if not self.speaker_on:
            self.stop_speaking()

    def play_sound(self, path, block=False, loops=1, force=False, kind='sound'):
        """
        Plays a sound or music file (wav, mp3, ogg, ...) on the WonderEcho speaker. Stops anything already playing.
        Silent while the voice and sound are off (set_speaker), unless force is True.

        Args:
            path (str): The file, e.g. 'static/music/missionimpossible.mp3'.
            block (bool, optional): True waits until it has finished.
            loops (int, optional): How many times to play it. -1 repeats until stop_sound().
            force (bool, optional): True plays it even with the voice and sound off.
            kind (str, optional): 'sound', 'music' or 'voice': which volume it plays at (sound_volume,
                                  music_volume or voice_volume, 0-100, on top of the speaker volume).
        """
        if not self.speaker_on and not force:
            return
        if not os.path.exists(path):
            self.logger.warning(f"Sound file not found: {path}")
            return
        level = max(0, min(100, getattr(self, f'{kind}_volume', 100))) / 100
        if level <= 0:
            return # turned all the way down
        self.stop_sound()
        if path.lower().endswith('.wav') and loops == 1 and level >= 1:
            processes = [subprocess.Popen(['aplay', '-q', '-D', ALSA_DEVICE, path], stderr=subprocess.DEVNULL)]
        else:  # ffmpeg decodes anything, loops and turns it down; aplay plays it
            decoder = subprocess.Popen(['ffmpeg', '-loglevel', 'quiet', '-stream_loop', str(loops - 1 if loops > 0 else -1),
                                        '-i', path, '-filter:a', f'volume={level:.2f}',
                                        '-f', 'wav', '-ac', '2', '-ar', '44100', '-'],
                                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            player = subprocess.Popen(['aplay', '-q', '-D', ALSA_DEVICE], stdin=decoder.stdout, stderr=subprocess.DEVNULL)
            decoder.stdout.close()  # aplay owns the pipe now
            processes = [decoder, player]
        with self._sound_lock:
            self._sound_processes = processes
        if block:
            processes[-1].wait()
            for p in processes:
                p.wait()

    def _signal_sound(self, sig):
        """Sends a signal to the processes playing sound. Returns them, or [] if nothing is playing."""
        with self._sound_lock:
            processes = list(getattr(self, '_sound_processes', []))
        if not any(p.poll() is None for p in processes):
            return []
        for p in processes:
            if p.poll() is None:
                try:
                    p.send_signal(sig)
                except ProcessLookupError:
                    pass
        return processes

    def stop_sound(self):
        """Stops the sound or music that is playing."""
        processes = self._signal_sound(signal.SIGCONT)  # A paused process can't finish stopping
        if processes:
            self._signal_sound(signal.SIGTERM)
            for p in processes:
                try:
                    p.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()

    def pause_sound(self):
        """Pauses the sound or music (resume_sound() carries on)."""
        self._signal_sound(signal.SIGSTOP)

    def resume_sound(self):
        """Carries on after pause_sound()."""
        self._signal_sound(signal.SIGCONT)

    def is_playing(self):
        """True while a sound or music file is playing."""
        with self._sound_lock:
            return any(p.poll() is None for p in getattr(self, '_sound_processes', []))

    # The old SoundInterface names, so existing code keeps working
    def load_mp3(self, song):
        self._music = song
    def play_music(self, times=-1):
        self.play_sound(getattr(self, '_music', ''), loops=times, kind='music')
    pause_music, unpause_music, stop_music = pause_sound, resume_sound, stop_sound

    def set_volume(self, percent=80):
        """
        Sets the WonderEcho speaker volume.

        Args:
            percent (float): 0-100. Values 0.0-1.0 are treated as fractions (the old SoundInterface style).
        """
        if 0 < percent <= 1:
            percent *= 100
        percent = int(max(0, min(100, percent)))
        subprocess.run(['amixer', '-q', '-c', MIXER_CARD, 'sset', MIXER_CONTROL, f'{percent}%'],
                       stderr=subprocess.DEVNULL)

    def get_volume(self):
        """The speaker volume 0-100, or None if it can't be read."""
        result = subprocess.run(['amixer', '-c', MIXER_CARD, 'sget', MIXER_CONTROL], capture_output=True, text=True)
        match = re.search(r'\[(\d+)%\]', result.stdout)
        return int(match.group(1)) if match else None

    #-------------------------------------------
    # Speaking (text to speech)
    def say(self, text, block=False, voice=None, force=False, progress=None):
        """
        Speaks text out loud. Sentences are spoken in order, in the background. While the voice and sound are off
        (set_speaker) the text is only printed and logged, unless force is True.

        Args:
            text (str): What to say.
            block (bool, optional): True waits until it has been said.
            voice (str, optional): 'openai', 'piper' or 'espeak-ng' to use that voice. None uses the voice chosen
                                   with set_llm_settings() (Piper unless changed), falling back to espeak-ng.
            force (bool, optional): True speaks even with the voice and sound off (e.g. testing a voice).
            progress (dict, optional): The command this answers, marked as done once it has been said.
        """
        text = str(text or '').strip()
        if not text:
            self._set_stage(progress, 'done', "Done")
            return
        if not self.speaker_on and not force:
            self._set_stage(progress, 'done', self._done_detail(progress))
            self.logger.info(f"say (voice off): {text}")
            print(f"[{self.name} says, voice off] {text}")
            return
        done = threading.Event()
        self._speaking.set()
        self._speech_queue.put((text, done, voice, force, progress))
        if block:
            done.wait()

    def _making_sound(self):
        """True while the robot is talking or playing anything, so the microphone is hearing the robot itself."""
        return self.is_speaking() or self.is_playing()

    def is_speaking(self):
        """True while there is speech waiting or being spoken."""
        return self._speaking.is_set()

    def stop_speaking(self):
        """Drops any speech still waiting and stops the sentence being spoken."""
        while not self._speech_queue.empty():
            try:
                _, done, _, _, progress = self._speech_queue.get_nowait()
                done.set()
                self._set_stage(progress, 'done', self._done_detail(progress))
            except queue.Empty:
                break
        self.stop_sound()

    def _speech_loop(self):
        while True:
            text, done, voice, force, progress = self._speech_queue.get()
            try:
                self.logger.info(f"say: {text}")
                path = self._synthesise(text, voice)
                if path:
                    self.play_sound(path, block=True, force=force, kind='voice') # silent if the voice was turned off meanwhile
                    os.remove(path)
                else:
                    print(f"[{self.name} says] {text}")
            except Exception as e:
                print(f"[{self.name} says] {text}   (voice failed: {e})")
                self.logger.error(f"voice failed: {e}")
                self._fail_stage(progress, 'text_to_speech')
            finally:
                done.set()
                self._set_stage(progress, 'done', self._done_detail(progress))
                if self._speech_queue.empty():
                    self._speaking.clear()

    def _synthesise(self, text, voice=None):
        """Turns text into a temporary WAV file with the best voice available (or the one asked for, if it can be
        used). Returns its path, or None."""
        path = tempfile.NamedTemporaryFile(suffix='.wav', delete=False).name
        engine = voice or self.settings.get('voice', 'piper')
        client = self._openai() if engine == 'openai' else None
        if client:
            try:
                audio = client.audio.speech.create(model=TTS_MODEL, voice=TTS_VOICE, input=text, response_format='wav')
                with open(path, 'wb') as f:
                    f.write(audio.content)
                return path
            except Exception as e:
                self.logger.warning(f"OpenAI voice failed, using a backup voice: {e}")
        if engine in ('openai', 'piper') and self._piper_available():
            try:
                with self._piper_lock:
                    if not self._piper or self._piper[0] != self.piper_voice:
                        # onnxruntime prints a harmless "GPU device discovery failed" warning when it is
                        # imported on the Pi (there is no GPU it can use), so hide stderr while importing it
                        saved, null = os.dup(2), os.open(os.devnull, os.O_WRONLY)
                        os.dup2(null, 2)
                        try:
                            import onnxruntime
                        except Exception:
                            pass
                        finally:
                            os.dup2(saved, 2); os.close(saved); os.close(null)
                        from piper import PiperVoice
                        self._piper =(self.piper_voice, PiperVoice.load(self.piper_voice))
                    with wave.open(path, 'wb') as wav:
                        self._piper[1].synthesize_wav(text, wav)
                return path
            except Exception as e:
                self.logger.warning(f"Piper voice failed, using espeak-ng: {e}")
        if has_program('espeak-ng'):
            subprocess.run(['espeak-ng', '-v', ESPEAK_VOICE, '-s', '150', '-w', path, text])
            return path
        os.remove(path)
        return None

    def _piper_available(self):
        if not hasattr(self, '_has_piper'):
            try:
                import importlib.util
                self._has_piper = importlib.util.find_spec('piper') is not None
            except Exception:
                self._has_piper = False
        return self._has_piper and os.path.exists(self.piper_voice)

    def list_piper_voices(self):
        """
        The Piper voices installed in PIPER_DIR.

        Returns:
            list: [{'name', 'language', 'accent', 'speaker', 'quality'}] sorted by language then name, e.g.
                  {'name': 'en_GB-alan-medium', 'language': 'en_GB', 'accent': 'English (Great Britain)',
                   'speaker': 'alan', 'quality': 'medium'}
        """
        voices = []
        try:
            files = sorted(f for f in os.listdir(PIPER_DIR) if f.endswith('.onnx'))
        except OSError:
            return voices
        for file in files:
            name = file[:-len('.onnx')]
            config_path = os.path.join(PIPER_DIR, file + '.json')
            if not os.path.exists(config_path):
                continue # Piper can't use a voice without its .onnx.json
            parts = name.split('-')
            language, speaker, quality = (parts + ['', '', ''])[:3] if len(parts) >= 3 else (name, name, '')
            accent = PIPER_VOICE_NOTES.get(speaker)
            if not accent:
                try:
                    with open(config_path) as f:
                        info = json.load(f).get('language', {})
                    accent = ' '.join(filter(None, [info.get('name_english'),
                                                    info.get('country_english') and f"({info['country_english']})"]))
                except Exception:
                    pass
            accent = accent or language
            voices.append({'name': name, 'language': language, 'accent': accent,
                           'speaker': speaker.replace('_', ' '), 'quality': quality})
        return sorted(voices, key=lambda v: (v['language'], v['name']))

    def get_piper_voice(self):
        """The name of the Piper voice in use, e.g. 'en_GB-alan-medium'."""
        return os.path.basename(self.piper_voice)[:-len('.onnx')]

    def set_piper_voice(self, name, save=True):
        """
        Chooses the Piper voice the robot speaks with (when it isn't using the OpenAI voice).

        Args:
            name (str): A voice from list_piper_voices(), e.g. 'en_US-lessac-medium'.
            save (bool, optional): True remembers the choice next time the robot starts.

        Returns:
            bool: True if the voice was found.
        """
        name = os.path.basename(str(name or ''))
        if name.endswith('.onnx'):
            name = name[:-len('.onnx')]
        path = os.path.join(PIPER_DIR, name + '.onnx')
        if not name or not os.path.exists(path) or not os.path.exists(path + '.json'):
            return False
        self.piper_voice = path
        self.logger.info(f"Piper voice: {name}")
        if save:
            try:
                os.makedirs(os.path.dirname(PIPER_VOICE_FILE), exist_ok=True)
                with open(PIPER_VOICE_FILE, 'w') as f:
                    f.write(name)
            except OSError as e:
                self.logger.warning(f"Couldn't save the Piper voice choice: {e}")
        return True

    def _load_piper_choice(self):
        """The voice saved by set_piper_voice(), or PIPER_VOICE."""
        try:
            with open(PIPER_VOICE_FILE) as f:
                path = os.path.join(PIPER_DIR, os.path.basename(f.read().strip()) + '.onnx')
            if os.path.exists(path) and os.path.exists(path + '.json'):
                return path
        except OSError:
            pass
        return PIPER_VOICE

    #-------------------------------------------
    # Microphone: recording and speech to text
    def record(self, seconds=5, path='static/recording.wav'):
        """
        Records the microphone to a WAV file. Works while listening too (the microphone is shared).

        Returns:
            str: The file path.
        """
        mic = MicStream()
        try:
            chunks = []
            for _ in range(int(math.ceil(seconds * MIC_RATE / CHUNK))):
                chunk = mic.read()
                if not chunk:
                    break
                chunks.append(chunk)
        finally:
            mic.close()
        with open(path, 'wb') as f:
            f.write(wav_bytes(b''.join(chunks)))
        return path

    def stream_microphone(self, batch=4, max_delay=1.0):
        """
        Yields the live microphone as raw 16 kHz mono 16 bit samples, about 120 ms at a time, for the dashboard's
        "Hear mic" button. Shares the microphone with listening. Ends when the microphone stops or the caller
        stops asking for more (close() on the generator).
        """
        mic = MicStream(max_seconds=max_delay) # a slow browser drops old audio instead of falling behind
        try:
            while True:
                chunks = []
                for _ in range(batch):
                    chunk = mic.read()
                    if not chunk:
                        return
                    chunks.append(chunk)
                yield b''.join(chunks)
        finally:
            mic.close()

    def listen_once(self, timeout=None):
        """
        Waits for someone to say something, then returns the words (no wake word needed). Blocks until done.
        Not while start_listening() is running.

        Returns:
            str: The words heard ('' if nothing was heard or there is no speech to text available).
        """
        mic = MicStream()
        try:
            audio = self._record_sentence(mic, timeout or self.start_timeout)
        finally:
            mic.close()
        return self.speech_to_text(audio) if audio else ''

    def speech_to_text(self, audio):
        """
        Turns recorded speech into words with the chosen engine (see set_llm_settings), falling back to Vosk.

        Args:
            audio (bytes): 16 kHz mono 16 bit samples, or a whole WAV file.

        Returns:
            str: The words ('' if none, or no speech to text available).
        """
        samples = audio[44:] if audio.startswith(b'RIFF') else audio  # Skip a WAV header
        samples = boost_speech(samples) # the WonderEcho mic is quiet even at full gain: normal speech is ~600-1000
        chosen = self.settings.get('speech_to_text', 'moonshine-small')
        order = {'openai': ['openai', 'moonshine-small', 'vosk'], 'moonshine-small': ['moonshine-small', 'vosk'],
                 'moonshine-tiny': ['moonshine-tiny', 'vosk'], 'vosk': ['vosk']}[chosen]
        for engine in order:
            try:
                if engine == 'openai':
                    client = self._openai()
                    if client is None:
                        continue
                    result = client.audio.transcriptions.create(model=STT_MODEL, file=('speech.wav', wav_bytes(samples)),
                                                                language='en')
                    return result.text.strip()
                if engine.startswith('moonshine'):
                    transcriber = self._get_moonshine(engine)
                    if transcriber is None:
                        continue
                    floats = np.frombuffer(samples, dtype=np.int16).astype(np.float32) / 32768.0
                    # Moonshine can drop the last word if the audio stops dead: add a little silence
                    floats = np.concatenate([floats, np.zeros(MIC_RATE // 2, dtype=np.float32)])
                    transcript = transcriber.transcribe_without_streaming(floats.tolist(), MIC_RATE)
                    return ' '.join(line.text.strip() for line in transcript.lines).strip()
                if engine == 'vosk':
                    model = self._get_vosk_model()
                    if model is None:
                        continue
                    from vosk import KaldiRecognizer
                    recogniser = KaldiRecognizer(model, MIC_RATE)
                    recogniser.AcceptWaveform(samples)
                    return json.loads(recogniser.FinalResult()).get('text', '').strip()
            except Exception as e:
                self.logger.warning(f"{engine} speech to text failed: {e}")
        return ''

    def _moonshine_available(self):
        if not hasattr(self, '_has_moonshine'):
            try:
                import importlib.util
                self._has_moonshine = importlib.util.find_spec('moonshine_voice') is not None
            except Exception:
                self._has_moonshine = False
        return self._has_moonshine

    def _get_moonshine(self, engine='moonshine-small'):
        """The Moonshine model for 'moonshine-small' or 'moonshine-tiny', loaded the first time (downloaded if
        needed, which takes a minute). Returns None if it can't be loaded."""
        if not self._moonshine_available():
            return None
        with self._moonshine_lock:
            if engine in self._moonshine:
                return self._moonshine[engine]
            try:
                from pathlib import Path
                from moonshine_voice import Transcriber, get_model_for_language, ModelArch
                arch = ModelArch.SMALL_STREAMING if engine == 'moonshine-small' else ModelArch.TINY_STREAMING
                start = time.time()
                path, arch = get_model_for_language('en', arch, cache_root=Path(MOONSHINE_DIR),
                                                    on_progress=lambda *args: None)
                self._moonshine[engine] = Transcriber(model_path=path, model_arch=arch)
                self.logger.info(f"{engine} loaded in {time.time() - start:.1f} s")
            except Exception as e:
                self.logger.error(f"{engine} couldn't be loaded, using Vosk: {e}")
                self._moonshine[engine] = None
            return self._moonshine[engine]

    def _vosk_available(self):
        if not hasattr(self, '_has_vosk'):
            try:
                import importlib.util
                self._has_vosk = importlib.util.find_spec('vosk') is not None and os.path.isdir(VOSK_MODEL)
            except Exception:
                self._has_vosk = False
        return self._has_vosk

    def _get_vosk_model(self):
        """The Vosk model, loaded the first time. None if Vosk isn't installed."""
        if not self._vosk_available():
            return None
        with self._vosk_lock:
            if self._vosk_model is None:
                from vosk import Model, SetLogLevel
                SetLogLevel(-1)
                self._vosk_model = Model(VOSK_MODEL)
            return self._vosk_model

    def _check_stop_word(self, chunk):
        """
        Always-on "stop": feeds the microphone to a Vosk recogniser that only knows STOP_WORDS (and some decoys).
        When it hears one while the robot is busy (a task, a routine or a held drive button), it stops the robot
        straight away, without the wake word or a language model.
        """
        if not self.settings.get('stop_word') or self.robot is None:
            return
        if self._stop_recogniser is None:
            model = self._get_vosk_model()
            if model is None:
                return
            from vosk import KaldiRecognizer
            self._stop_recogniser = KaldiRecognizer(model, MIC_RATE, json.dumps(STOP_WORDS + STOP_DECOYS + ['[unk]']))
        recogniser = self._stop_recogniser
        if recogniser.AcceptWaveform(chunk):
            words = json.loads(recogniser.Result()).get('text', '').split()
        else:
            words = json.loads(recogniser.PartialResult()).get('partial', '').split()
        if not any(word in STOP_WORDS for word in words):
            return
        recogniser.Reset()
        # is_busy includes a paused task, so "stop" still ends it
        busy = getattr(self.robot, 'is_busy', True) or getattr(self.robot, 'dashboard_driving', False)
        if not (busy or self._doing_steps) or time.monotonic() - self._last_stop_word < 2.0:
            return
        self._last_stop_word = time.monotonic()
        self.logger.info("stop word heard: stopping")
        if hasattr(self.robot, 'override_voice'):
            self.robot.override_voice()  # also drops the steps of a spoken command that are still to come
        reply = self.run_command('stop')
        self._heard_count += 1
        self.transcript.append({'n': self._heard_count, 'time': datetime.now().strftime('%H:%M:%S'),
                                'heard': 'stop (heard without the wake word)', 'reply': reply})
        self.say(reply)

    def _record_sentence(self, mic, start_timeout, noise=None, already_heard=()):
        """
        Records one sentence: waits up to start_timeout seconds for speech to start, then records until
        silence_seconds of quiet (or max_record_seconds).

        Args:
            noise (float, optional): How loud the room is when nobody talks. Without it, it is measured from
                the next 0.3 s, so only leave it out when nobody has started talking yet (e.g. after "I'm here").
            already_heard (list, optional): Chunks just heard, ending with the one that set this off, so the
                start of the speech isn't lost.

        Returns:
            bytes: The samples (with a little audio from just before the speech started), or b'' if none. None if the
                robot started talking (or playing a sound) meanwhile: the recording would have its own voice in it.
        """
        heard_itself = self._making_sound()  # already playing (e.g. music) when asked to record: carry on regardless
        chunk_time = CHUNK / MIC_RATE
        before = deque(maxlen=int(0.3 / chunk_time))  # Keeps the start of the first word
        if noise is None: # Learn how loud the room is from the first 0.3 s
            noise = float(np.median([chunk_level(mic.read()) for _ in range(10)]))
        threshold = max(SPEECH_START_LEVEL, 2.0 * noise)
        recorded, quiet_time, started = [], 0.0, None
        for chunk in already_heard:
            before.append(chunk)
        if already_heard and chunk_level(already_heard[-1]) > threshold:
            started = time.monotonic() # speech has already started
            self.recording = True
            recorded.extend(before)
        deadline = time.monotonic() + start_timeout
        while self.listening or self._listen_thread is None:
            chunk = mic.read()
            if not chunk:
                break
            if not heard_itself and self._making_sound():
                self.recording = False
                return None
            self.sound_level = level = chunk_level(chunk)
            if started is None:
                before.append(chunk)
                if level > threshold:
                    started = time.monotonic()
                    self.recording = True
                    recorded.extend(before)
                elif time.monotonic() > deadline:
                    return b''
                continue
            recorded.append(chunk)
            quiet_time = quiet_time + chunk_time if level < threshold else 0.0
            if quiet_time >= self.silence_seconds or time.monotonic() - started > self.max_record_seconds:
                break
        self.recording = False
        # Ignore clicks and bumps: real speech lasts longer than about 0.4 s
        return b''.join(recorded) if len(recorded) * chunk_time > self.silence_seconds + 0.4 else b''

    #-------------------------------------------
    # Listening on a background thread
    def start_listening(self, wake_word=True, respond=True, on_wake=None, on_heard=None, on_loud_sound=None,
                        on_chip_command=None):
        """
        Starts listening in a background thread. With the wake word, say "Hello Hiwonder", wait for "I'm here",
        then say a command. Each thing heard is understood, carried out and answered out loud (unless respond=False).

        Args:
            wake_word (bool, optional): True waits for "Hello Hiwonder" first; False responds to any speech.
            respond (bool, optional): True carries out commands and speaks replies; False only reports the words
                                      (to on_heard and last_heard), for your own code to act on.
            on_wake (function, optional): Called with no arguments when the wake word is heard.
            on_heard (function, optional): Called with the words heard, e.g. on_heard("move forward").
            on_loud_sound (function, optional): Called with the loudness when something louder than loud_threshold
                                                (a clap, a bang) is heard while waiting.
            on_chip_command (function, optional): Called with the code, e.g. (0x01, 0x00), of a command word
                                                  recognised by the WonderEcho chip itself (works offline).
        """
        if self.listening:
            return
        self.wake_word, self.respond = wake_word, respond
        self.on_wake, self.on_heard = on_wake or self.on_wake, on_heard or self.on_heard
        self.on_loud_sound = on_loud_sound or self.on_loud_sound
        self.on_chip_command = on_chip_command or self.on_chip_command
        if wake_word and not self._open_serial():
            self.wake_word = False
        self.listening = True
        self._listen_thread = threading.Thread(target=self._listen_loop, daemon=True, name='voice-listen')
        self._listen_thread.start()
        engine = self.settings.get('speech_to_text', '')
        if engine.startswith('moonshine'): # load it now, so the first sentence isn't slow
            threading.Thread(target=self._get_moonshine, args=(engine,), daemon=True).start()
        if self.describe_backends()['speech_to_text'] == 'none':
            self.logger.warning("No speech to text available (install Moonshine or Vosk), so only the "
                                "wake word, chip command words and loud sounds are reported.")

    def stop_listening(self):
        """Stops the listening thread."""
        self.listening = False
        if self._listen_thread is not None:
            self._listen_thread.join(timeout=3)
            self._listen_thread = None
        if self._serial is not None and not self._wake_watching: # the wake word watch keeps using it
            self._serial.close()
            self._serial = None

    def stop(self):
        """Stops listening, watching for the wake word, speaking and any sound. Call when finished."""
        self.stop_wake_word_watch()
        self.stop_listening()
        self.stop_speaking()

    def _open_serial(self, quiet=False):
        """Opens the WonderEcho's serial port (if it isn't open already). Returns True if it is open."""
        if self._serial is not None:
            return True
        import serial
        try:
            self._serial = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=0)
            self._serial.reset_input_buffer()
            return True
        except Exception as e:
            self._serial = None
            if not quiet:
                self.logger.warning(f"Can't open the WonderEcho serial port {SERIAL_PORT} ({e}); "
                                    f"listening without the wake word")
            return False

    #-------------------------------------------
    # "Hello Hiwonder" while listening is off
    def start_wake_word_watch(self):
        """
        Watches for "Hello Hiwonder" in the background while listening is off. Hearing it says "I'm here" and
        turns listening on without the wake word (the same as pressing Listen on the dashboard), so commands
        are heard straight away until stop_listening(). Only reads the WonderEcho chip's serial port, not the mic.
        """
        if self._wake_watch_thread is not None:
            return
        self._wake_watching = True
        self._wake_watch_thread = threading.Thread(target=self._wake_watch_loop, daemon=True, name='voice-wake-watch')
        self._wake_watch_thread.start()

    def stop_wake_word_watch(self):
        """Stops watching for "Hello Hiwonder" while listening is off."""
        self._wake_watching = False
        if self._wake_watch_thread is not None:
            self._wake_watch_thread.join(timeout=2)
            self._wake_watch_thread = None
        if self._serial is not None and not self.listening:
            self._serial.close()
            self._serial = None

    def _wake_watch_loop(self):
        warned = False
        while self._wake_watching:
            if self.listening: # the listening thread has the chip while it runs
                time.sleep(0.2)
                continue
            if not self._open_serial(quiet=warned):
                warned = True
                time.sleep(10) # try again later (e.g. the WonderEcho was plugged in after start-up)
                continue
            try:
                code = self._read_chip()
            except Exception as e:
                self.logger.warning(f"Wake word watch: can't read {SERIAL_PORT} ({e})")
                try:
                    self._serial.close()
                except Exception:
                    pass
                self._serial = None
                time.sleep(5)
                continue
            if code is None:
                time.sleep(0.05)
                continue
            if code != WAKE_PACKET or self.listening or not self._wake_watching:
                continue # chip command words only count while listening
            self.logger.info("wake word heard: listening")
            self._call(self.on_wake)
            self._say_prompt(WAKE_PHRASE, WAKE_SOUND)  # "I'm here"
            self.start_listening(wake_word=False)

    def _read_chip(self):
        """Reads the WonderEcho's serial port. Returns the (byte3, byte4) code of a whole packet, or None."""
        if self._serial is None:
            return None
        data = self._serial.read(self._serial.in_waiting or 1)
        self._chip_buffer = getattr(self, '_chip_buffer', b'') + data
        start = self._chip_buffer.find(b'\xaa\x55')
        if start < 0:
            self._chip_buffer = self._chip_buffer[-1:]
            return None
        packet = self._chip_buffer[start:start + 5]
        if len(packet) < 5:
            self._chip_buffer = self._chip_buffer[start:]
            return None
        self._chip_buffer = self._chip_buffer[start + 5:]
        return (packet[2], packet[3]) if packet[4] == 0xFB else None

    def _say_prompt(self, text, fallback_wav):
        """Says a short listening prompt ("I'm here") in the Piper voice, or plays fallback_wav if Piper can't be
        used. The spoken WAV is kept for each voice so the prompt plays straight away next time."""
        path = self._prompt_wav(text)
        if not path:
            path = fallback_wav if os.path.exists(fallback_wav) else None
        if path:
            self.play_sound(path, block=True, kind='voice')

    def _prompt_wav(self, text):
        """The cached Piper WAV for a prompt in the current voice (made the first time), or None."""
        if not self._piper_available():
            return None
        key = (self.piper_voice, text)
        cache = self.__dict__.setdefault('_prompt_cache', {})
        if key not in cache or not os.path.exists(cache[key]):
            try:
                path = self._synthesise(text, 'piper')
            except Exception as e:
                self.logger.warning(f"couldn't make the '{text}' prompt: {e}")
                return None
            if not path:
                return None
            cache[key] = path
        return cache[key]

    def _listen_loop(self):
        # Make the prompts now so "I'm here" plays without a delay after the wake word
        threading.Thread(target=lambda: [self._prompt_wav(t) for t in (WAKE_PHRASE, NO_VOICE_PHRASE)],
                         daemon=True, name='voice-prompts').start()
        mic = MicStream()
        recent = deque(maxlen=10)        # the last 0.3 s, so the start of a sentence isn't lost (Listen mode)
        room_levels = deque(maxlen=100)  # loudness of the last 3 s without talking, to tell speech from the room
        ignore_until = 0.0               # the robot's own voice is ignored until this time.monotonic()
        try:
            while self.listening:
                self.state = 'waiting for "Hello Hiwonder"' if self.wake_word else 'listening'
                chunk = mic.read()
                if not chunk:
                    self.logger.warning("The microphone stopped")
                    break
                self.sound_level = level = chunk_level(chunk)
                if level > self.loud_threshold and self.on_loud_sound and not self.is_speaking() and not self.is_playing():
                    self._call(self.on_loud_sound, level)
                if self._making_sound():
                    ignore_until = time.monotonic() + OWN_VOICE_ECHO
                own_voice = time.monotonic() < ignore_until
                if not own_voice: # don't hear our own voice saying "stop"
                    try:
                        self._check_stop_word(chunk)
                    except Exception as e:
                        self.logger.error(f"stop word check failed, turning it off: {e}")
                        self.settings['stop_word'] = False

                if self.wake_word:
                    code = self._read_chip()
                    if code is None or code == SLEEP_PACKET:
                        continue
                    if code != WAKE_PACKET:
                        self._chip_command(code)
                        continue
                    self.logger.info("wake word heard")
                    self._call(self.on_wake)
                    self._say_prompt(WAKE_PHRASE, WAKE_SOUND)  # "I'm here"
                    mic.flush()
                    self.state = 'listening'
                    audio = self._record_sentence(mic, self.start_timeout)
                else:
                    if own_voice:
                        recent.clear()  # or the end of our own voice would be put at the start of the next command
                        continue
                    recent.append(chunk)
                    room = float(np.median(room_levels)) if room_levels else 0.0
                    if level <= max(SPEECH_START_LEVEL, 2.0 * room):
                        room_levels.append(level)
                        continue
                    audio = self._record_sentence(mic, 0.5, noise=room, already_heard=list(recent))
                    recent.clear()

                if self.listening and audio is not None:
                    self._handle_audio(audio)
                # Don't hear our own voice: wait until the reply has been spoken, then throw that audio away
                while self.listening and self._making_sound():
                    self.state = 'speaking'
                    ignore_until = time.monotonic() + OWN_VOICE_ECHO
                    time.sleep(0.05)
                mic.flush()
        except Exception as e:
            self.logger.error(f"Listening stopped: {e}")
        finally:
            mic.close()
            self.listening = self.recording = False
            self.state = 'off'

    def _chip_command(self, code):
        self.last_chip_command = code
        name = CHIP_COMMANDS.get(code)
        self.logger.info(f"Chip command word {code[0]:02X} {code[1]:02X}" + (f" ({name})" if name else ""))
        self._call(self.on_chip_command, code)
        if name and self.respond and name in self.commands:
            self.run_command(name)

    def _handle_audio(self, audio):
        if not audio:
            if self.wake_word:
                self._say_prompt(NO_VOICE_PHRASE, NO_VOICE_SOUND)
            return
        level = speech_level(audio)
        earlier = self.progress if self.progress and self.progress['stage'] != 'done' else None  # still being done
        if level < self.min_command_level:  # too quiet to be meant for the robot: background chatter
            self.logger.info(f"ignored quiet speech: level {level:.0f} (needs {self.min_command_level})")
            if not earlier:
                progress = self._begin_progress('hear')
                self._fail_stage(progress, 'hear')
                self._set_stage(progress, 'done', "Too quiet to be a command")
            if self.wake_word:  # they did say the wake word, so tell them it wasn't heard
                self._say_prompt(NO_VOICE_PHRASE, NO_VOICE_SOUND)
            return
        if os.path.exists(HEARD_SOUND):
            self.play_sound(HEARD_SOUND)
        self.state = 'understanding'
        progress = self._begin_progress('hear')
        progress['since'] -= len(audio) / 2 / MIC_RATE  # how long they talked for (16 bit samples)
        self._set_stage(progress, 'speech_to_text', "Turning the sound into words")
        text = self.speech_to_text(audio)
        if not text:
            self._fail_stage(progress, 'speech_to_text')
            self._set_stage(progress, 'done', "Couldn't make out any words")
            if earlier and earlier['stage'] != 'done':
                self.progress = earlier  # it was only a noise: go back to showing the command still being done
            if self.describe_backends()['speech_to_text'] == 'none':
                self.say("I can hear you, but I need Moonshine or Vosk installed to understand words.")
            return
        print(f"Voice agent heard: {text}")
        self.logger.info(f"heard (level {level:.0f}): {text}")
        self.last_heard = text
        self._heard_count += 1
        line = {'n': self._heard_count, 'time': datetime.now().strftime('%H:%M:%S'), 'heard': text, 'reply': None}
        self.transcript.append(line) # shown straight away; the reply is added when it is ready
        self._call(self.on_heard, text)
        if self.respond:
            # Worked on in its own thread, so the microphone keeps listening: a new command said while the
            # language model is still thinking replaces this one (see process_text)
            self.state = 'thinking'
            def respond():
                try:
                    line['reply'] = self.process_text(text, speak=True, progress=progress)
                except Exception as e:
                    self.logger.error(f"command failed: {e}")
                    self._set_stage(progress, 'done', "Something went wrong")
            threading.Thread(target=respond, daemon=True, name='voice-command').start()
        else:
            self._set_stage(progress, 'done', "Heard")

    def _call(self, callback, *args):
        """Runs a user callback without letting its errors stop the listening thread."""
        if callback:
            try:
                callback(*args)
            except Exception as e:
                self.logger.error(f"Callback {getattr(callback, '__name__', callback)} failed: {e}")

    #-------------------------------------------
    # Progress: which part of the agent is working on the newest command (the bar on the Voice Agent card)
    def _begin_progress(self, stage, detail='', typed=False):
        """Starts following a new command, which the dashboard then shows instead of the last one. Stages are 'hear',
        'speech_to_text', 'waiting', 'language_model', 'action', 'text_to_speech' and 'done'."""
        progress = {'stage': stage, 'detail': detail, 'since': time.monotonic(), 'limit': None, 'times': {},
                    'failed': [], 'typed': typed}
        self.progress = progress
        return progress

    def _set_stage(self, progress, stage, detail='', limit=None):
        """Moves a command on to its next stage, adding up how long the last one took. limit: seconds allowed."""
        if progress is None or progress['stage'] == 'done':
            return
        now = time.monotonic()
        last = progress['stage']
        progress['times'][last] = progress['times'].get(last, 0.0) + now - progress['since']
        progress.update(stage=stage, detail=detail, since=now, limit=limit)

    def _fail_stage(self, progress, stage):
        if progress is not None and stage not in progress['failed']:
            progress['failed'].append(stage)

    def get_progress(self):
        """
        Where the newest command has got to.

        Returns:
            dict: {'recording': True while someone is talking, 'stage', 'detail': a short sentence, 'seconds': time in
                  this stage, 'limit': seconds allowed or None, 'times': {stage: seconds} finished so far, 'failed':
                  [stages], 'typed'}. 'stage' is None before the first command.
        """
        progress = self.progress
        if progress is None:
            return {'recording': self.recording, 'stage': None}
        return {'recording': self.recording, 'stage': progress['stage'], 'detail': progress['detail'],
                'seconds': round(time.monotonic() - progress['since'], 1), 'limit': progress['limit'],
                'times': {stage: round(seconds, 1) for stage, seconds in dict(progress['times']).items()},
                'failed': list(progress['failed']), 'typed': progress['typed']}

    #-------------------------------------------
    # Understanding and carrying out commands
    def type_command(self, text, speak=True):
        """
        A command typed on the dashboard instead of spoken. It goes in the transcript and to the same brain as
        speech (process_text), so the language model can use its tools: describe_view sends the camera picture to
        GPT with an OpenAI key, or the detection data with OpenRouter. Runs in the background; the reply appears in
        the transcript when it is ready.

        Args:
            text (str): The command, e.g. "turn left 90 degrees" or "what can you see?".
            speak (bool, optional): True says the reply out loud as well.

        Returns:
            dict: The transcript line (its 'reply' is filled in later).
        """
        text = text.strip()
        self.last_heard = text
        self._heard_count += 1
        line = {'n': self._heard_count, 'time': datetime.now().strftime('%H:%M:%S'), 'heard': text, 'reply': None,
                'typed': True}
        self.transcript.append(line)
        self.logger.info(f"typed: {text}")
        progress = self._begin_progress('waiting', typed=True)

        def run():
            try:
                line['reply'] = self.process_text(text, speak=speak, progress=progress)
            except Exception as e:
                self.logger.error(f"typed command failed: {e}")
                self._set_stage(progress, 'done', "Something went wrong")
                line['reply'] = f"Sorry, something went wrong: {e}"
        threading.Thread(target=run, daemon=True, name='typed_command').start()
        return line

    def process_text(self, text, speak=True, progress=None):
        """
        Understands a sentence, carries out any commands in it and works out a reply. Used by the listening thread,
        and handy for testing without talking: VOICE.process_text("turn left 90 degrees").

        Args:
            text (str): What the user said.
            speak (bool, optional): True says the reply out loud.
            progress (dict, optional): The command's progress so far (_begin_progress). None starts a new one.

        Returns:
            str: The reply.

        It goes in two parts:
          1. Plan: simple commands are planned by the keyword matcher straight away. Anything else goes to the
             language model, which answers with a plan: what to say, a face to show and the steps to do in order
             (see _ask_for_plan and prompts/voice_agent.md). Without a language model the keywords are the backup.
          2. Act: the face is shown, the reply said, and the steps done one after another (see _carry_out).
        A newer command makes one that is still being planned give up straight away. If the newer one turns out to
        be an action, it also cuts short the older one's steps. A plan that only asks something (INFO_COMMANDS,
        e.g. "what's your battery?") lets them carry on.
        """
        with self._number_lock:
            self._command_number += 1
            number = self._command_number
        if progress is None:
            progress = self._begin_progress('waiting', typed=True)
        quick = self._quick_command(text)
        if quick == [('stop', {})]:
            self._set_stage(progress, 'action', "Stopping")
            # "stop" never waits behind another command, and makes the agent drop anything still running or queued
            if hasattr(self.robot, 'override_voice'):
                self.robot.override_voice()
            reply = str(self.run_command('stop'))
            self.history.append({'time': datetime.now().strftime('%H:%M:%S'), 'heard': text, 'reply': reply,
                                 'actions': [{'command': 'stop', 'arguments': {}, 'result': reply}]})
            self.logger.info(f"reply: {reply}  (stop jumped the queue)")
            self._say_reply(reply, speak, progress)
            return reply

        # Timing, logged as "timing:" lines in logs/voice.log, to see where the time goes
        asked = time.monotonic()
        since = self._override_count()  # a person taking over after this drops the command's actions
        llm_seconds = []
        plan, path = None, 'quick keyword'
        if quick:  # simple commands: done straight away, without waiting for a language model
            plan = {'reply': '', 'emotion': None, 'steps': quick}
        else:
            client, model = self._chat_client()
            path = 'LLM' if client else 'keyword'
            if client:
                try:
                    plan = self._ask_for_plan(client, model, text, number, progress, llm_seconds)
                except Superseded:
                    path = 'skipped'
                except Exception as e:
                    self._fail_stage(progress, 'language_model')
                    self.logger.warning(f"language model failed, using keyword commands: {e}")
                    path = 'keyword fallback'
            if plan is None and path != 'skipped':
                plan = self._keyword_plan(text)
        if path != 'skipped' and number != self._command_number:
            path = 'skipped'  # a newer command arrived while this one was being planned
        if path == 'skipped':
            reply = "Skipped, because a newer command arrived."
            self.history.append({'time': datetime.now().strftime('%H:%M:%S'), 'heard': text, 'reply': reply,
                                 'actions': []})
            self.logger.info(f"timing: skipped after {time.monotonic() - asked:.1f}s, LLM calls "
                             f"[{', '.join(f'{s:.1f}' for s in llm_seconds) or 'none'}] s for {text[:40]!r}")
            self._say_reply(reply, False, progress)  # says nothing: the newer command answers
            return reply
        return self._carry_out(text, plan, path, since, speak, progress, asked, llm_seconds)

    def _carry_out(self, text, plan, path, since, speak, progress, asked, llm_seconds):
        """The second part of process_text: shows the plan's face, says its reply and does its steps."""
        steps = plan['steps']
        acting = any(name not in INFO_COMMANDS for name, _ in steps)
        if acting and self._override_count() != since:  # a person took over while it was being planned
            plan = {'reply': "I've dropped that, because you took over.", 'emotion': None, 'steps': []}
            steps, acting = [], False
        mine = None  # this command's action number, if it acts
        if acting:
            with self._number_lock:
                self._action_number += 1
                mine = self._action_number
            if self._acting:  # an older command is still doing its steps: cut it short
                self._interrupt_older()
        planned = time.monotonic()
        actions, results, note = [], [], None
        with (self._action_lock if acting else contextlib.nullcontext()):
            waited = time.monotonic() - planned
            superseded = mine is not None and mine != self._action_number  # an even newer action came meanwhile
            if not superseded:
                if acting:
                    self._acting = True
                try:
                    emotion = plan.get('emotion')
                    if emotion and self.robot is not None and 'show_emotion' in self.commands:
                        result = str(self.run_command('show_emotion', emotion=emotion))
                        actions.append({'command': 'show_emotion', 'arguments': {'emotion': emotion},
                                        'result': result})
                    if plan['reply'] and steps and speak:
                        self.say(plan['reply'])  # said while the steps start, so the robot says what it's about to do
                    results, note = self._run_steps(steps, actions, mine, since, progress)
                finally:
                    if acting:
                        self._acting = False
            superseded = mine is not None and mine != self._action_number

        # What to say afterwards. The keyword matcher has no reply of its own, so it says what each step did; the
        # language model's reply has been said already, so only what the steps found out or what went wrong is added.
        if plan['reply']:
            after = [result for name, result in results
                     if name in ANSWER_COMMANDS or result.startswith(self.STEP_FAILED)]
        else:
            after = [result for name, result in results]
        after = ' '.join(after + ([note] if note else []))
        reply = ' '.join(part for part in (plan['reply'], after) if part) or \
            ("Okay." if actions else "Sorry, I didn't understand that.")
        self.last_reply = reply
        self._conversation.extend([{'role': 'user', 'content': text},
                                   {'role': 'assistant', 'content': json.dumps(
                                       {'reply': reply, 'emotion': plan.get('emotion'),
                                        'steps': [{'command': name, 'arguments': arguments}
                                                  for name, arguments in steps]})}])
        self.history.append({'time': datetime.now().strftime('%H:%M:%S'), 'heard': text,
                             'reply': reply, 'actions': actions})
        self.logger.info(f"reply: {reply}  actions: {actions}")
        self.logger.info(f"timing: {path} path, LLM calls [{', '.join(f'{s:.1f}' for s in llm_seconds) or 'none'}] s, "
                         f"waited {waited:.1f}s for an older command's actions, "
                         f"{'cut short by a newer command, ' if superseded else ''}"
                         f"total {time.monotonic() - asked:.1f}s for {text[:40]!r}")
        if superseded:  # says nothing: the newer command answers
            self._say_reply(reply, False, progress)
        elif plan['reply'] and steps and speak:
            self._say_reply(after, speak, progress)  # the reply itself was said before the steps
        else:
            self._say_reply(reply, speak, progress)
        return reply

    def _interrupt_older(self):
        """
        A newer spoken action is starting while an older command is still doing its steps: cuts short the step it
        is doing (a spoken move or turn). Its other steps are left out too, as _run_steps sees the newer action
        number. It isn't a person taking over (override_voice): a task or routine started by voice is only stopped if
        the newer action needs the robot (see _take_over).
        """
        robot = self.robot
        if robot is None:
            return
        self.logger.info("a newer action arrived: cutting short the older command's steps")
        if hasattr(robot, 'interrupt_spoken'):
            robot.interrupt_spoken()
        elif hasattr(robot, 'stop'):
            robot.stop()

    def _say_reply(self, reply, speak, progress):
        """The last stage: says the reply (if the voice is on), then marks the command as done."""
        if speak and self.speaker_on and reply:
            self._set_stage(progress, 'text_to_speech', "Saying the reply")
            self.say(reply, progress=progress)
        else:
            if speak and reply:
                self.say(reply)  # the voice is off: only printed and logged
            self._set_stage(progress, 'done', self._done_detail(progress))

    def _done_detail(self, progress):
        return "Done, but the language model didn't answer" if progress and 'language_model' in progress['failed'] else "Done"

    #-------------------------------------------
    # The language model's plan
    def _ask_for_plan(self, client, model, text, number, progress, llm_seconds):
        """
        Asks the language model what to do, in one request. It is told prompts/voice_agent.md, with the commands,
        what the robot is doing and what its camera detectors can see filled in, then the recent conversation.

        Returns:
            dict: {'reply', 'emotion', 'steps': [(command, arguments)]} (see parse_plan).
        Raises Superseded if a newer command arrives while it waits (number is this command's number).
        """
        messages = [{'role': 'system', 'content': self._voice_prompt()}]
        messages += list(self._conversation)
        messages.append({'role': 'user', 'content': text})
        limit = client.timeout if isinstance(client.timeout, (int, float)) else self.llm_timeout
        self._set_stage(progress, 'language_model', "Working out what you want", limit)
        started = time.monotonic()
        try:
            response = self._ask_llm(client, number, model=model, messages=messages, temperature=0.3,
                                     **self._json_format())
        finally:
            llm_seconds.append(time.monotonic() - started)
        content = response.choices[0].message.content
        try:
            plan = parse_plan(content)
        except ValueError as e:  # small models sometimes answer in plain words: use the keywords instead
            self.logger.warning(f"the language model didn't answer with a plan ({e}): {str(content)[:200]!r}")
            self._fail_stage(progress, 'language_model')
            plan = self._keyword_plan(text)
            if not plan['steps'] and clean_reply(content):
                plan['reply'] = clean_reply(content)
            return plan
        if plan['emotion'] not in self._emotions():
            plan['emotion'] = None
        plan['steps'] = [(name, self._known_arguments(name, arguments)) for name, arguments in plan['steps']]
        self.logger.info(f"plan: {plan}")
        return plan

    def _keyword_plan(self, text):
        """The offline backup: a plan from the keyword matcher (see _match_keywords)."""
        steps = self._match_keywords(normalise_command(text))
        return {'reply': '' if steps else "Sorry, I don't know how to do that yet.", 'emotion': None, 'steps': steps}

    def _json_format(self):
        """Asks for a JSON answer where the service is known to support it (OpenAI and Ollama)."""
        if self.settings.get('provider') in ('openai', 'ollama'):
            return {'response_format': {'type': 'json_object'}}
        return {}

    def _known_arguments(self, name, arguments):
        """Only the settings the command has, so a made-up one doesn't make it fail."""
        command = self.commands.get(name)
        if command is None:
            return arguments
        known = command['parameters'].get('properties', {})
        return {key: value for key, value in arguments.items() if key in known}

    def _emotions(self):
        """The faces show_emotion can show, e.g. ['happy', 'sad', ...]."""
        command = self.commands.get('show_emotion')
        if command is None:
            return []
        return list(command['parameters'].get('properties', {}).get('emotion', {}).get('enum', []))

    def _voice_prompt(self):
        """prompts/voice_agent.md with its {words} filled in."""
        return load_prompt(VOICE_PROMPT, name=self.name, emotions=', '.join(self._emotions()) or 'none',
                           commands=self._describe_commands(), time=datetime.now().strftime('%-I:%M %p'),
                           status=self._status_context(), camera=self._camera_context())

    def _describe_commands(self):
        """
        One line per command for the prompt: "- turn(degrees: number): Turn on the spot. ...". show_emotion is
        left out (the plan has its own emotion), and so is describe_view without an OpenAI key: then it could
        only use the detections, which are in the prompt already.
        """
        lines = []
        for name, command in self.commands.items():
            if name == 'show_emotion' or (name == 'describe_view' and not self.api_key):
                continue
            settings = []
            for key, schema in command['parameters'].get('properties', {}).items():
                kind = '|'.join(str(choice) for choice in schema['enum']) if schema.get('enum') else \
                    schema.get('type', 'any')
                if schema.get('type') == 'array':
                    kind = f"list of {schema.get('items', {}).get('type', 'any')}"
                setting = f"{key}: {kind}"
                if schema.get('description'):
                    setting += f" ({schema['description']})"
                settings.append(setting)
            lines.append(f"- {name}({', '.join(settings)}): {command['description']}")
        return '\n'.join(lines)

    def _status_context(self):
        """What the robot is doing, for the prompt."""
        if self.robot is None:
            return "No robot is connected, so you can talk but not move."
        try:
            return self._cmd_status()
        except Exception as e:
            return f"What you are doing couldn't be read ({e})."

    def _camera_context(self):
        """
        What the camera detectors that are on can see right now, for a language model: cleaned-up JSON for the
        bigger online models (OpenRouter and OpenAI), plain sentences for the small models Ollama runs on the Pi.
        """
        camera = getattr(self.robot, 'CAMERA', None)
        if camera is None:
            return "Your camera isn't running, so you can't see anything."
        try:
            detectors = camera.get_detectors()
            detections = camera.get_detection_data()
            frame = camera.get_rgb_frame()
        except Exception as e:
            self.logger.warning(f"couldn't read the camera detections: {e}")
            return "Your camera detectors couldn't be read."
        if not detectors:
            return "None of your camera detectors are on, so you can't tell what is in front of you."
        height, width = frame.shape[:2] if frame is not None else (480, 640)
        if self.settings.get('provider') in ('openrouter', 'openai'):
            data = json.dumps(clean_detections(detectors, detections, width, height), separators=(',', ':'))
            return ("Your camera detectors' latest results (JSON). 'position' is where it is in the picture, "
                    "'box_percent' how much of the picture it covers (bigger is usually closer), 'distance' is in "
                    "mm, 'found' false means nothing was found:\n" + data)
        seen = describe_detections(detectors, detections, width)
        return "Your camera detectors report: " + (" ".join(seen) if seen else "nothing.")

    def _ask_llm(self, client, number, **request):
        """
        One language model request, with a hard time limit. The client's own timeout only fires when the server
        goes silent, and some services (e.g. OpenRouter) keep the connection alive while a slow model works, so a
        request could take minutes. This gives up after the client's timeout (LLM_TIMEOUT) whatever happens, or
        as soon as a newer command arrives (raises Superseded). A request given up on finishes in the background
        and its answer is thrown away.
        """
        limit = client.timeout if isinstance(client.timeout, (int, float)) else self.llm_timeout
        result, done = {}, threading.Event()
        def ask():
            try:
                result['response'] = client.chat.completions.create(**request)
            except Exception as e:
                result['error'] = e
            finally:
                done.set()
        threading.Thread(target=ask, daemon=True, name='llm-request').start()
        deadline = time.monotonic() + limit
        while not done.wait(0.1):
            if number is not None and number != self._command_number:
                raise Superseded()
            if time.monotonic() > deadline:
                raise TimeoutError(f"no answer from the language model in {limit:g} s")
        if 'error' in result:
            raise result['error']
        return result['response']

    # How a step's result starts when it couldn't be done (see _take_over and run_command)
    STEP_FAILED = ('Sorry,', "You're driving me", INTERRUPTED, "I don't have a command")

    def _run_steps(self, steps, actions, mine, since, progress):
        """
        Carries out commands one after another, adding each to actions. If the command acts (mine is its action
        number), the rest are left out when a person takes over or a newer action arrives. They are also left out
        when a step can't be done.

        Returns:
            tuple: ([(command, result), ...], a note about the steps left out or None)
        """
        results, note = [], None
        self._doing_steps = mine is not None and len(steps) > 1
        try:
            for n, (name, arguments) in enumerate(steps, 1):
                if mine is not None and self._override_count() != since:
                    note = "I've stopped, because you took over."
                    break
                if mine is not None and mine != self._action_number:
                    if results:
                        note = "I left out the rest, because a newer command arrived."
                    break
                self._set_stage(progress, 'action', f"Doing: {name.replace('_', ' ')}" +
                                (f" (step {n} of {len(steps)})" if len(steps) > 1 else ''))
                result = str(self.run_command(name, **arguments))
                actions.append({'command': name, 'arguments': arguments, 'result': result})
                results.append((name, result))
                if result.startswith(self.STEP_FAILED):
                    break
        finally:
            if mine is not None:
                self._doing_steps = False
        return results, note

    def _quick_command(self, text):
        """
        Short, plain commands the keyword matcher is sure about ("stop", "turn left 90 degrees", "move forward 2
        seconds, then turn around"), so they can be done at once, in order. Questions, chat and anything with a
        step it isn't sure about go to the language model.

        Returns:
            list: [(command name, arguments), ...], or [] to ask the language model.
        """
        steps = split_steps(text)
        if len(steps) > 1:
            matches = [self._quick_step(step) for step in steps]
            background = list(getattr(self.robot, 'TASKS', [])) + list(getattr(self.robot, 'ROUTINES', []))
            if all(len(match) == 1 for match in matches) \
                    and not any(re.search(r"\b(until|unless|again|repeat|times)\b", step) for step in steps) \
                    and not any(match[0][0] == 'stop' or match[0][0] in background for match in matches[:-1]):
                return [match[0] for match in matches]  # (a stop or a task that keeps running can only come last)
        return self._quick_step(text)

    def _quick_step(self, text):
        """_quick_command for one step."""
        text = normalise_command(text)
        if not text or len(text.split()) > 7:
            return []
        if re.search(r"\b(and|then|after|before|why|how|who|when|where|which|what|joke|story|explain|if|could|would|should|tell"
                     r"|don't|dont|not|never)\b", text):
            return []
        matches = self._match_keywords(text)
        if any(name in ('greet', 'describe_view') for name, _ in matches):
            return []  # better answered by the language model
        return matches

    def _match_keywords(self, text):
        """
        Simple commands understood without a language model, e.g. "move forward two seconds", "turn left 90 degrees",
        "stop", "open the claw", "pick up", "what's the time". Commands added with add_command(phrases=[...]) are
        matched too.

        Returns:
            list: [(command name, arguments), ...]
        """
        for name, command in self.commands.items():
            if any(phrase in text for phrase in command.get('phrases', [])):
                return [(name, {})]
        text = fix_misheard_numbers(text)
        seconds = parse_number(re.search(r'([\w.]+(?: and a half)?)\s+seconds?', text).group(1), None) \
            if re.search(r'[\w.]+\s+seconds?', text) else None
        metres = None
        found = re.search(r'([\w.]+(?: \w+)?)\s+(?:met(?:re|er)s?|m\b)', text)
        if found:
            metres = parse_number(found.group(1))
        found = re.search(r'([\w.]+(?: \w+)?)\s+(?:centimet(?:re|er)s?|cm\b)', text)
        if found and parse_number(found.group(1)) is not None:
            metres = parse_number(found.group(1)) / 100.0
        degrees = None
        found = re.search(r'([\w.]+(?: and \w+| \w+ and \w+| \w+)?)\s+degrees?', text)
        if found:
            degrees = parse_number(found.group(1))

        # Detections: "look for faces", "look for red", "detect objects", "stop looking" (before "stop")
        if re.search(r'\bstop (?:looking|detecting|detection|searching)\b|\b(?:turn|switch) off (?:the )?detect', text):
            return [('stop_looking', {})]
        found = re.search(r'\b(?:look(?:ing)? for|detect|search for|find)\b', text)
        if found:
            rest = text[found.end():]
            colours = [c for c in self._colour_names() if re.search(rf'\b{c}\b', rest)]
            for target, words in (('objects', r'objects?|things?|stuff'), ('faces', r'faces?|people|persons?'),
                                  ('colours', r'colou?rs?'), ('lines', r'lines?')):
                if re.search(rf'\b({words})\b', rest):
                    return [('look_for', {'target': target, 'colours': colours})]
            if colours:  # "look for red"
                return [('look_for', {'target': 'colours', 'colours': colours})]
        if re.search(r'\b(stop|halt|freeze|stay)\b', text):
            return [('stop', {})]
        if re.search(r'\b(spin|turn) (all the way )?around\b|full (turn|circle)|360', text):
            return [('turn', {'degrees': 360 if re.search(r'spin|full|360', text) else 180})]
        # Camera: "look up", "look left 30 degrees", "tilt the camera up", "centre the camera", "look straight ahead"
        # (checked before driving, so "look left" isn't a turn and "look ahead" isn't a move)
        if re.search(r'\b(cent(?:re|er)|reset|straighten) (?:the |your )?(?:camera|head|view)\b'
                     r'|\b(?:camera|head) (?:to the )?(?:cent(?:re|er)|middle|straight)\b'
                     r'|\blook (?:straight(?: ahead| forwards?)?|ahead|forwards?|in front)\b', text):
            return [('look', {'direction': 'centre'})]
        found = re.search(r'\blook (up|down|left|right)\b'
                          r'|\b(?:tilt|point|move|turn|pan) (?:the |your )?(?:camera|head) (up|down|left|right)\b'
                          r'|\btilt (up|down)\b|\bpan (left|right)\b', text)
        if found:
            return [('look', {'direction': next(g for g in found.groups() if g), 'degrees': degrees})]
        if re.search(r'\bturn\b|\brotate\b', text) and re.search(r'\b(left|right)\b', text):
            sign = 1 if 'left' in text else -1
            return [('turn', {'degrees': sign * (degrees or 90)})]
        # "drive left/right" curves forward like the dashboard's Drive buttons (not a sideways slide)
        found = re.search(r'\b(?:drive|curve|steer|veer) (?:to the )?(left|right)\b', text)
        if found:
            return [('drive', {'direction': found.group(1), 'seconds': seconds})]
        for direction, words in (('forward', r'forwards?|ahead|straight'), ('backward', r'backwards?|back|reverse'),
                                 ('left', r'(slide|strafe|move|go) left'), ('right', r'(slide|strafe|move|go) right')):
            if re.search(rf'\b({words})\b', text):
                return [('move', {'direction': direction, 'seconds': seconds, 'distance': metres})]
        if re.search(r'\bpick (it |that |this )?up\b', text):
            return [('pick_up', {})]  # lower, close the claw, lift
        if re.search(r'\b(put|place|drop) (it |that |this )?down\b|\bdrop it\b', text):
            return [('put_down', {})]  # lower, open the claw, lift
        for part, actions in (('claw', r'claw|gripper|hand'), ('arm', r'arm|lift')):
            if re.search(rf'\b({actions})\b', text):
                for action, words in (('open', r'open'), ('close', r'close|shut'), ('raise', r'raise|lift|up'),
                                      ('lower', r'lower|down')):
                    if re.search(rf'\b({words})\b', text):
                        if part == 'claw' and action in ('open', 'close'):
                            return [('claw', {'action': action})]
                        if action in ('raise', 'lower'):
                            return [('arm', {'action': action})]
        # Just the claw words on their own: "grab", "release", "let go", "open", "close it"
        if not re.search(r'\b(arm|lift|camera|head|eyes?|door|window)\b', text):
            if re.search(r'\b(grab|grip|close|shut)\b', text):
                return [('claw', {'action': 'close'})]
            if re.search(r'\b(release|let go|open)\b', text):
                return [('claw', {'action': 'open'})]
        for emotion in ('happy', 'sad', 'cute', 'proud', 'playful', 'evil', 'wink', 'crying'):
            if re.search(rf'\b{emotion}\b', text) and re.search(r'\b(be|look|face|show|feel|make)\b', text):
                return [('show_emotion', {'emotion': emotion})]
        if re.search(r'\b(battery|voltage|charge)\b', text):
            return [('battery', {})]
        if re.search(r'\bwhat time\b|\bthe time\b', text):
            return [('tell_time', {})]
        if re.search(r'\b(hello|hi|hey)\b', text) or re.search(r'your name', text):
            return [('greet', {})]
        if re.search(r'\bwhat (can|do) you see\b|\blook at\b|\bdescribe\b', text):
            return [('describe_view', {'question': text})]
        return []

    def add_command(self, name, function, description, parameters=None, phrases=None):
        """
        Teaches the agent a new command. A language model calls it when the user asks for it (using the
        description); without one it is run when any of the phrases is heard.

        Args:
            name (str): Command name, e.g. 'dance'.
            function (function): Called with the parameters as keyword arguments. Whatever it returns is used in
                                 the reply (a string like "I danced" works well).
            description (str): What it does, for the language model, e.g. "Makes the robot dance".
            parameters (dict, optional): JSON schema properties, e.g. {'seconds': {'type': 'number'}}.
            phrases (list, optional): Words that trigger it without a language model, e.g. ['dance', 'boogie'].

        Example:
            VOICE.add_command('dance', my_dance, "Makes the robot dance", phrases=['dance'])
        """
        self.commands = {**self.commands, name: {
            'function': function, 'description': description,
            'parameters': {'type': 'object', 'properties': parameters or {}, 'required': []},
            'phrases': [p.lower() for p in (phrases or [])],
        }}

    def remove_command(self, name):
        """Forgets a command (including the built-in ones, e.g. remove_command('move'))."""
        self.commands = {key: command for key, command in self.commands.items() if key != name}

    def run_command(self, name, **arguments):
        """
        Runs a command by name, e.g. run_command('turn', degrees=90).

        Returns:
            The command's result (usually a short sentence), or an error message.
        """
        command = self.commands.get(name)
        if command is None:
            return f"I don't have a command called {name}."
        try:
            result = command['function'](**arguments)
            self.logger.info(f"Ran {name}({arguments}) -> {result}")
            return result if result is not None else "Done."
        except Exception as e:
            self.logger.error(f"{name} failed: {e}")
            return f"Sorry, {name.replace('_', ' ')} didn't work: {e}"

    #-------------------------------------------
    # The robot's tasks and routines as voice commands
    MAX_VOICE_TIMELIMIT = 60 # seconds: the longest a task or routine started by voice may run
    # Routines that only move the camera (never the wheels) may run longer by voice: name -> seconds (the default
    # when no time is asked for, and the most allowed). Matches the dashboard's Track Face button.
    LONG_VOICE_TIMELIMITS = {'face_tracking': 300}

    def add_robot_commands(self, robot):
        """
        Makes a voice command for each of the robot's goal behaviours (in robot_behaviours/) and routines
        (robot.ROUTINES, in robot_routines/), so "start face tracking" or "start automated search" works.
        Each command starts the task or routine on its own thread (robot.start_task / robot.start_routine) and
        answers straight away, so the agent keeps listening and "stop" still works while it runs.
        The description and settings come from the function's docstring and arguments, so a new task or routine
        becomes a voice command by itself. Call it again after the files have been reloaded.
        """
        for name in self._robot_commands: # from last time
            self.remove_command(name)
        self._robot_commands = set()
        goals = getattr(robot, 'GOAL_BEHAVIOURS', {}) # name -> class; setup() has the settings
        for kind, names, start in (('task', [*goals, *getattr(robot, 'TASKS', [])], robot.start_task),
                                   ('routine', getattr(robot, 'ROUTINES', []), robot.start_routine)):
            for name in names:
                function = goals[name].setup if name in goals else getattr(type(robot), name, None)
                if function is None:
                    self.logger.warning(f"{kind} {name} is listed but doesn't exist")
                    continue
                if name in self.commands:
                    self.logger.warning(f"{kind} {name} has no voice command: there is already one called {name}")
                    continue
                self._robot_commands.add(name)
                description, parameters = describe_function(function)
                if name in goals:
                    description = goals[name].about()
                spoken = name.replace('_', ' ')
                if 'timelimit' in parameters: # tell the model the voice time limit, not the function's own default
                    default, limit = self._voice_timelimits(name, function)
                    parameters['timelimit']['description'] = (
                        f"Seconds to run before stopping by itself. Leave it out unless the user asks for a time: "
                        f"it then runs for {default:g} seconds. At most {limit:g}.")
                self.add_command(name, self._robot_command(name, spoken, start, function),
                                 f"Start the {kind} '{spoken}': {description} It keeps going until it finishes or "
                                 f"is stopped.", parameters,
                                 phrases=[f"{verb} {spoken}" for verb in ('start', 'begin', 'run', 'do')])

    def _voice_timelimits(self, name, function):
        """(default, most) seconds a task or routine may run when started by voice."""
        if name in self.LONG_VOICE_TIMELIMITS:
            limit = float(self.LONG_VOICE_TIMELIMITS[name])
            return limit, limit
        default = inspect.signature(function).parameters['timelimit'].default
        default = default if isinstance(default, (int, float)) else self.MAX_VOICE_TIMELIMIT
        return min(float(default), self.MAX_VOICE_TIMELIMIT), float(self.MAX_VOICE_TIMELIMIT)

    def _robot_command(self, name, spoken, start, function):
        """The function the voice command for one task or routine runs."""
        accepts_timelimit = 'timelimit' in inspect.signature(function).parameters
        def command(**settings):
            how_long = ''
            if accepts_timelimit: # spoken commands never run for long (see MAX_VOICE_TIMELIMIT)
                default, limit = self._voice_timelimits(name, function)
                timelimit = settings.get('timelimit', default)
                timelimit = default if not isinstance(timelimit, (int, float)) or timelimit <= 0 else timelimit
                settings['timelimit'] = min(float(timelimit), limit)
                seconds = settings['timelimit']
                how_long = f" for {seconds / 60:g} minutes" if seconds >= 120 else f" for {seconds:g} seconds"
            start(name, when_done=lambda: self.say(f"{spoken.capitalize()} has finished."), **settings)
            return f"Starting {spoken}{how_long}."
        return command

    def _override_count(self):
        return getattr(self.robot, 'override_count', 0)

    def _take_over(self, wheels=False):
        """
        A spoken action (move, turn, claw...) is a person taking over, so a running routine is stopped first. (While
        behaviours are being played, the action interrupts the robot's goal instead: see _do.) Returns a reason to
        refuse for a wheel command (wheels=True) while a dashboard drive button is held (the dashboard wins), else None.
        """
        robot = self._need_robot()
        if wheels and getattr(robot, 'dashboard_driving', False):
            return "You're driving me from the dashboard, so I'll leave the wheels to you."
        if getattr(robot, 'is_busy', False) and not getattr(robot, 'behaviours', None):
            robot.stop_task()
        return None

    def _do(self, name, function):
        """Does a spoken action. Returns None, or what to say if a more important behaviour or a person cut it short."""
        robot = self._need_robot()
        if not hasattr(robot, 'do_spoken'): # a plain ClawPi
            function()
        elif not robot.do_spoken(name, function):
            return INTERRUPTED
        return None

    #-------------------------------------------
    # Built-in commands (ported from Hiwonder's llm_control tools, using the ClawPi interface)
    def _add_default_commands(self):
        number, string = {'type': 'number'}, {'type': 'string'}
        self.add_command('move', self._cmd_move,
            "Drive in a straight line: forward, backward, or left/right which SLIDES sideways without turning "
            "(only when the user says slide, strafe, move or go left/right). Give seconds or distance (metres); "
            "defaults to 2 seconds, at most 5.",
            {'direction': dict(string, enum=['forward', 'backward', 'left', 'right']),
             'seconds': number, 'distance': dict(number, description='metres')})
        self.add_command('drive', self._cmd_drive,
            "Drive forward in a curve to the left or right, like a car (the dashboard's Drive buttons). Use this "
            "when the user says drive left/right. Seconds defaults to 2, at most 5.",
            {'direction': dict(string, enum=['left', 'right']), 'seconds': number})
        self.add_command('look_for', self._cmd_look_for,
            "Turn on a camera detection: objects, faces, colours or lines (e.g. 'look for faces'). For colours, "
            "optionally the colours to look for, e.g. ['red'].",
            {'target': dict(string, enum=['objects', 'faces', 'colours', 'lines']),
             'colours': {'type': 'array', 'items': string}})
        self.add_command('stop_looking', self._cmd_stop_looking,
            "Turn off all camera detections ('stop looking'). Also ends face tracking.")
        self.add_command('turn', self._cmd_turn, "Turn on the spot. Positive degrees turn left, negative right.",
                         {'degrees': number})
        self.add_command('stop', self._cmd_stop, "Stop moving, and stop any task or routine that is running.")
        self.add_command('status', self._cmd_status, "Say what the robot is doing: its task, routine and behaviours.",
                         phrases=['what are you doing', 'status'])
        self.add_command('claw', self._cmd_claw, "Open or close the claw (gripper).",
                         {'action': dict(string, enum=['open', 'close'])})
        self.add_command('arm', self._cmd_arm, "Raise or lower the claw's arm.",
                         {'action': dict(string, enum=['raise', 'lower'])})
        self.add_command('look', self._cmd_look,
            "Point the camera (the robot's head): up, down, left or right by some degrees (defaults to 20), or "
            "'centre' to look straight ahead again. Only the camera moves, not the wheels.",
            {'direction': dict(string, enum=['up', 'down', 'left', 'right', 'centre']), 'degrees': number})
        self.add_command('pick_up', self._cmd_pick_up, "Pick up the object in front of the claw.")
        self.add_command('put_down', self._cmd_put_down, "Put down whatever the claw is holding.")
        self.add_command('show_emotion', self._cmd_emotion, "Show a face on the robot's screen.",
                         {'emotion': dict(string, enum=['happy', 'sad', 'wink', 'proud', 'evil', 'playful',
                                                        'cute', 'crying', 'awkward', 'dissatisfied'])})
        self.add_command('battery', self._cmd_battery, "Check the battery voltage.")
        self.add_command('describe_view', self._cmd_describe_view,
            "Look through the camera and answer a question about what the robot can see.",
            {'question': string})
        self.add_command('tell_time', lambda: f"It's {datetime.now().strftime('%-I:%M %p')}.",
                         "Say the current time.")
        self.add_command('greet', lambda: f"Hello, I'm {self.name}.", "Say hello and the robot's name.")

    def _need_robot(self):
        if self.robot is None:
            raise RuntimeError("no robot is connected")
        return self.robot

    def _cmd_move(self, direction='forward', seconds=None, distance=None):
        robot = self._need_robot()
        refusal = self._take_over(wheels=True)
        if refusal:
            return refusal
        speed = getattr(robot, 'default_speed', 0.2)
        if distance:
            seconds = abs(distance) / speed
        seconds = min(float(seconds or 2.0), 5.0)  # Safety limit for spoken commands
        move = robot.move_forward if direction in ('forward', 'backward') else robot.move_sideways
        interrupted = self._do('spoken_move', lambda: move(seconds, direction=direction))
        return interrupted or f"I moved {direction} for {seconds:g} seconds."

    def _cmd_drive(self, direction='left', seconds=None):
        robot = self._need_robot()
        refusal = self._take_over(wheels=True)
        if refusal:
            return refusal
        seconds = min(float(seconds or 2.0), 5.0)  # Safety limit for spoken commands
        turn = getattr(robot, 'TURN_SPEED', DRIVE_TURN_SPEED)
        interrupted = self._do('spoken_drive', lambda: robot.move(
            seconds, linear_x=getattr(robot, 'DRIVE_SPEED', DRIVE_SPEED), angular_z=turn if direction == 'left' else -turn))
        return interrupted or f"I drove {direction} for {seconds:g} seconds."

    def _colour_names(self):
        """The colours the camera knows (from its colour settings), e.g. ['red', 'green', 'blue', ...]."""
        camera = getattr(self.robot, 'CAMERA', None)
        return list(getattr(camera, 'lab_colours', {}) or {})

    def _cmd_look_for(self, target='objects', colours=None):
        camera = getattr(self._need_robot(), 'CAMERA', None)
        if camera is None:
            return "My camera isn't running."
        if target == 'objects':
            if not camera.load_detection_model('yolo26n'):  # takes a few seconds the first time
                return "I couldn't load my object detection model."
            camera.add_detector('detect_object')
        elif target == 'faces':
            camera.add_detector('detect_face')
        elif target == 'colours':
            known = self._colour_names()
            chosen = [c for c in (colours or []) if c in known] or \
                     [c for c in DEFAULT_LOOK_FOR_COLOURS if c in known]
            camera.set_detection_colours(chosen)
            camera.add_detector('detect_colour')
            return f"I'm looking for {', '.join(chosen)}." if chosen else "I don't know any colours to look for."
        elif target == 'lines':
            camera.set_line_detection_options(lines=True, crossings=True)
            camera.add_detector('detect_line')
        else:
            return f"I can't look for {target}."
        return f"I'm looking for {target}."

    def _cmd_stop_looking(self):
        camera = getattr(self._need_robot(), 'CAMERA', None)
        if camera is None:
            return "My camera isn't running."
        camera.end_detection()  # the same as the dashboard's stop detection button (also ends face tracking)
        return "I've stopped looking."

    def _cmd_turn(self, degrees=90):
        robot = self._need_robot()
        refusal = self._take_over(wheels=True)
        if refusal:
            return refusal
        degrees = max(-360.0, min(360.0, float(degrees)))
        def turn():
            try:
                robot.rotate_degrees(degrees)
            except RuntimeError:  # No odometry: turn for the time it should take
                speed = getattr(robot, 'default_turn_speed', 1.0)
                robot.rotate(abs(math.radians(degrees)) / speed, 'anticlockwise' if degrees > 0 else 'clockwise')
        interrupted = self._do('spoken_turn', turn)
        return interrupted or f"I turned {'left' if degrees > 0 else 'right'} {abs(degrees):g} degrees."

    def _cmd_stop(self):
        robot = self._need_robot()
        if hasattr(robot, 'stop_task'):
            robot.stop_task() # the task, the routine, any manoeuvre and the wheels
        else:
            robot.stop()
        return "Stopped."

    def _cmd_status(self):
        robot = self._need_robot()
        task, routine = getattr(robot, 'task', None), getattr(robot, 'routine', 'Ready')
        parts = []
        if task:
            parts.append(f"I'm doing {task.replace('_', ' ')}")
        if routine not in ('Ready', 'Shutdown', None):
            parts.append(f"running {routine.replace('_', ' ')}")
        behaviours = list(getattr(robot, 'behaviours', []))
        if getattr(robot, 'paused', False):
            parts.append("but I'm paused" if parts else "I'm paused")
        text = (', '.join(parts) + '.') if parts else "I'm not doing anything right now."
        if behaviours:
            text += " The behaviours I'm using are " + ' and '.join(b.replace('_', ' ') for b in behaviours) + "."
        return text[0].upper() + text[1:]

    def _cmd_claw(self, action='open'):
        robot = self._need_robot()
        refusal = self._take_over()
        if refusal:
            return refusal
        interrupted = self._do('spoken_claw', robot.open_claw if action == 'open' else robot.close_claw)
        return interrupted or f"Claw {'opened' if action == 'open' else 'closed'}."

    def _cmd_look(self, direction='up', degrees=None):
        robot = self._need_robot()
        if direction in ('centre', 'center'):
            robot.centre_camera_view()
            return "I'm looking straight ahead."
        step = abs(float(degrees or 20)) * (1 if direction in ('up', 'left') else -1)
        pan_step, tilt_step = (step, 0) if direction in ('left', 'right') else (0, step) # positive pan = left
        before = robot.get_camera_angles()
        # point_camera keeps it inside the gimbal's limits
        pan, tilt = robot.point_camera(robot.camera_pan + pan_step, robot.camera_tilt + tilt_step)
        if (pan, tilt) == before:
            return f"I can't look any further {direction}."
        return f"I looked {direction}."

    def _cmd_arm(self, action='raise'):
        robot = self._need_robot()
        refusal = self._take_over()
        if refusal:
            return refusal
        interrupted = self._do('spoken_arm', robot.lift_claw if action == 'raise' else robot.lower_claw)
        return interrupted or f"Arm {'raised' if action == 'raise' else 'lowered'}."

    def _cmd_pick_up(self):
        refusal = self._take_over()
        if refusal:
            return refusal
        return self._do('spoken_pick_up', self._need_robot().pick_up) or "I picked it up."

    def _cmd_put_down(self):
        refusal = self._take_over()
        if refusal:
            return refusal
        return self._do('spoken_put_down', self._need_robot().put_down) or "I put it down."

    def _cmd_emotion(self, emotion='happy'):
        self._need_robot().show_emotion(emotion)
        return f"Showing a {emotion} face."

    def _cmd_battery(self):
        volts = self._need_robot().get_battery_voltage()
        return f"My battery is at {volts:.1f} volts." if volts else "I couldn't read the battery."

    def _cmd_describe_view(self, question="What can you see?"):
        """
        Hiwonder's describe_current_view: answers a question about what the robot can see.
          - With an OpenAI key, the camera picture goes to GPT (VISION_MODEL), with the detections as extra hints.
          - Without one (or if GPT fails), the chosen language model (OpenRouter / Ollama) is given the data from
            the camera detectors that are on (objects, faces, pose, colours, line, depth) as text instead.
          - With no language model at all, the detections are read out directly.
        """
        camera = getattr(self._need_robot(), 'CAMERA', None)
        if camera is None:
            return "I can't see anything, my camera isn't running."
        frame = camera.get_rgb_frame()
        height, width = frame.shape[:2] if frame is not None else (480, 640)
        detectors = camera.get_detectors()
        detections = camera.get_detection_data()
        seen = describe_detections(detectors, detections, width)
        context = ("My camera detectors report: " + " ".join(seen)) if seen else "None of my camera detectors are on."

        # 1. GPT vision, when there is an OpenAI key and a picture
        openai = self._openai()
        if openai and frame is not None:
            try:
                import cv2
                ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                image = 'data:image/jpeg;base64,' + base64.b64encode(jpeg.tobytes()).decode()
                messages = [{'role': 'system', 'content': load_prompt(DESCRIBE_PICTURE_PROMPT)},
                            {'role': 'user', 'content': [{'type': 'text', 'text': f"{question}\n\n({context})"},
                                                         {'type': 'image_url', 'image_url': {'url': image}}]}]
                response = openai.chat.completions.create(model=VISION_MODEL, max_tokens=120, messages=messages)
                reply = clean_reply(response.choices[0].message.content)
                if reply:
                    return reply
            except Exception as e:
                self.logger.warning(f"GPT vision failed, using the detection data instead: {e}")

        # 2. The chosen language model, with the detection data (see _camera_context)
        client, model = self._chat_client()
        if client is not None:
            messages = [{'role': 'system', 'content': load_prompt(DESCRIBE_DETECTIONS_PROMPT)},
                        {'role': 'user', 'content': f"{self._camera_context()}\n\nQuestion: {question}"}]
            try:
                for _ in range(2):  # OpenRouter's free router sometimes picks a model that sends back nothing
                    response = client.chat.completions.create(model=model, max_tokens=120, messages=messages)
                    reply = clean_reply(response.choices[0].message.content)
                    if reply:
                        return reply
            except Exception as e:
                self.logger.warning(f"language model failed, reading out the detections: {e}")

        # 3. No language model: read the detections out
        if not detectors:
            return "None of my camera detectors are on. Turn on object detection and ask me again."
        return " ".join(seen)

    #-------------------------------------------
    def get_status(self):
        """
        Everything the dashboard might show.

        Returns:
            dict: {'listening', 'state', 'speaking', 'sound_level', 'backends', 'last_heard', 'last_reply',
                   'history', 'transcript'}
        """
        return {'listening': self.listening, 'state': self.state if self.listening else 'off',
                'speaking': self.is_speaking(), 'sound_level': round(self.sound_level),
                'backends': self.describe_backends(), 'last_heard': self.last_heard, 'last_reply': self.last_reply,
                'history': list(self.history), 'transcript': [dict(line) for line in self.transcript]}


#---------------------------------------------
# Test the voice agent on its own (no robot): python3 interfaces/voiceagentinterface.py
if __name__ == "__main__":
    VOICE = VoiceAgentInterface()
    print("Engines:", VOICE.describe_backends())
    VOICE.say("Hello, I am ready.", block=True)
    print('Typed test (no microphone):', VOICE.process_text("what time is it", speak=False))
    VOICE.start_listening(on_wake=lambda: print("Wake word!"),
                          on_heard=lambda text: print("Heard:", text),
                          on_loud_sound=lambda level: print("Loud sound", int(level)))
    try:
        input('Say "Hello Hiwonder" then a command. Press Enter to stop.\n')
    finally:
        VOICE.stop()
