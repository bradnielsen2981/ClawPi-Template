# The Voice Agent card (Dashboard and config page): listening and the voice on/off, the transcript, typed commands,
# hearing the microphone, and (config page only) the language model ("Brain") and the Piper voice and volume.

from flask import Blueprint, request, jsonify, Response, current_app
from routes.shared import get_robot, admin_only, CONFIG

bp = Blueprint('voice', __name__)


# LISTENING AND THE TRANSCRIPT--------------------------------------------------------------
@bp.route('/voice_status', methods=['GET'])
def voice_status():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False})
    voice = robot.SOUND
    reply = {'loaded':True, 'available':hasattr(voice, 'transcript'),
             'listening':getattr(voice, 'listening', False),
             'speaker_on':getattr(voice, 'speaker_on', False),
             'state':getattr(voice, 'state', 'off') if getattr(voice, 'listening', False) else 'off',
             'sound_level':round(getattr(voice, 'sound_level', 0)),
             'min_command_level':getattr(voice, 'min_command_level', 0), # quieter speech is ignored
             'transcript':[dict(line) for line in getattr(voice, 'transcript', [])]}
    if hasattr(voice, 'get_progress'):
        reply['progress'] = voice.get_progress() # which part of the agent is working (the progress bar)
    if request.args.get('backends') and hasattr(voice, 'describe_backends'):
        reply['backends'] = voice.describe_backends() # slower (checks for Ollama), so only when asked
    return jsonify(reply)

@bp.route('/start_listening', methods=['POST'])
def start_listening():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    current_app.logger.info('start listening')
    robot.SOUND.start_listening(wake_word=False) # Listen = hear commands straight away, no "Hello Hiwonder"
    return jsonify({'message':'listening', 'listening':getattr(robot.SOUND, 'listening', False)})

@bp.route('/stop_listening', methods=['POST'])
def stop_listening():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    current_app.logger.info('stop listening')
    robot.SOUND.stop_listening()
    return jsonify({'message':'not listening', 'listening':False})

# Voice and sound on or off (both start off when the robot loads)
@bp.route('/set_speaker', methods=['POST'])
def set_speaker():
    robot = get_robot()
    if not robot or not hasattr(robot.SOUND, 'set_speaker'):
        return jsonify({'message':'voice agent not running'})
    on = request.form.get('on') == 'true'
    robot.SOUND.set_speaker(on)
    current_app.logger.info(f"voice {'on' if on else 'off'}")
    return jsonify({'message':'voice on' if on else 'voice off', 'speaker_on':robot.SOUND.speaker_on})

# The live microphone for the "Hear mic" button: raw 16 kHz mono 16 bit samples, played by the browser with
# Web Audio (see static/js/voice_card.js). Shares the microphone with listening, so both work at once.
def micstream(robot):
    stream = robot.SOUND.stream_microphone()
    try:
        for samples in stream:
            if get_robot() is not robot: # the robot was shut down
                break
            yield samples
    finally:
        stream.close()

@bp.route('/micfeed')
def micfeed():
    robot = get_robot()
    if not robot or not hasattr(robot.SOUND, 'stream_microphone'):
        return '', 204
    response = Response(micstream(robot), mimetype='application/octet-stream')
    response.headers['Cache-Control'] = 'no-store'
    response.headers['X-Sample-Rate'] = '16000'
    return response

# A typed command: handled like speech (language model + tools), the reply is shown in the transcript
@bp.route('/type_command', methods=['POST'])
def type_command():
    robot = get_robot()
    if not robot or not hasattr(robot.SOUND, 'type_command'):
        return jsonify({'message':'voice agent not running'})
    text = request.form.get('text', '').strip()[:500]
    if not text:
        return jsonify({'message':'nothing typed'})
    robot.SOUND.type_command(text, speak=request.form.get('speak', 'true') == 'true')
    return jsonify({'message':'sent'})


# BRAIN: language model, API keys and speech engines------------------------------------------
# The keys are saved in secrets/llm_settings.json (in .gitignore) and are never sent back to the browser.
@bp.route('/llm_settings', methods=['GET'])
def llm_settings():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False})
    if not hasattr(robot.SOUND, 'get_llm_settings'):
        return jsonify({'loaded':True, 'available':False})
    return jsonify({'loaded':True, 'available':True, 'settings':robot.SOUND.get_llm_settings()})

@bp.route('/set_llm_settings', methods=['POST'])
def set_llm_settings():
    refused = admin_only()
    if refused:
        return refused
    robot = get_robot()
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
    current_app.logger.info(f"voice settings changed: {sorted(k for k in changes if k != 'api_key')}" +
                            (' and an API key' if 'api_key' in changes else ''))
    return jsonify({'message':'settings saved', 'settings':settings})

@bp.route('/test_llm', methods=['POST'])
def test_llm():
    robot = get_robot()
    if not robot or not hasattr(robot.SOUND, 'test_llm'):
        return jsonify({'ok':False, 'message':'voice agent not running'})
    return jsonify(robot.SOUND.test_llm())


# VOICE AND VOLUME: Piper voices and the speaker volume----------------------------------------
@bp.route('/voice_settings', methods=['GET'])
def voice_settings():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False})
    voice = robot.SOUND
    if not hasattr(voice, 'list_piper_voices'):
        return jsonify({'loaded':True, 'available':False})
    return jsonify({'loaded':True, 'available':True, 'voices':voice.list_piper_voices(),
                    'voice':voice.get_piper_voice(), 'volume':voice.get_volume(),
                    'min_command_level':getattr(voice, 'min_command_level', None),
                    'silence_seconds':CONFIG.get('voice.silence_seconds'), 'llm_timeout':CONFIG.get('voice.llm_timeout'),
                    'voice_volume':CONFIG.get('voice.voice_volume'), 'sound_volume':CONFIG.get('voice.sound_volume'),
                    'music_volume':CONFIG.get('voice.music_volume')})

@bp.route('/set_piper_voice', methods=['POST'])
def set_piper_voice():
    refused = admin_only()
    if refused:
        return refused
    robot = get_robot()
    if not robot or not hasattr(robot.SOUND, 'set_piper_voice'):
        return jsonify({'message':'voice not available'})
    name = request.form.get('voice', '')
    if not robot.SOUND.set_piper_voice(name, save=False):
        return jsonify({'message':f'no Piper voice called {name}'})
    CONFIG.set('voice.piper_voice', name, notify=False) # already in use, just remember it
    current_app.logger.info(f'piper voice: {name}')
    return jsonify({'message':'voice changed', 'voice':robot.SOUND.get_piper_voice()})

@bp.route('/say_test_phrase', methods=['POST'])
def say_test_phrase():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    text = request.form.get('text', '').strip()[:300]
    if not text:
        return jsonify({'message':'nothing to say'})
    if request.form.get('voice') and hasattr(robot.SOUND, 'set_piper_voice'):
        if robot.SOUND.set_piper_voice(request.form['voice'], save=False):
            CONFIG.set('voice.piper_voice', robot.SOUND.get_piper_voice(), notify=False)
    robot.SOUND.stop_speaking() # a new test replaces one still being spoken
    robot.SOUND.say(text, voice='piper', force=True) # a test is heard even with the voice off
    return jsonify({'message':'speaking'})

@bp.route('/set_min_command_level', methods=['POST'])
def set_min_command_level():
    refused = admin_only()
    if refused:
        return refused
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    try:
        level = max(0, min(3000, int(float(request.form.get('level', '')))))
    except ValueError:
        return jsonify({'message':'level must be a number'})
    CONFIG.set('voice.min_command_level', level) # saved, and the robot applies it (Robot.apply_config)
    return jsonify({'message':'quietest command set', 'min_command_level':getattr(robot.SOUND, 'min_command_level', level)})

@bp.route('/set_volume', methods=['POST'])
def set_volume():
    refused = admin_only()
    if refused:
        return refused
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    try:
        volume = max(0, min(100, int(float(request.form.get('volume', '')))))
    except ValueError:
        return jsonify({'message':'volume must be a number 0-100'})
    CONFIG.set('voice.volume', volume) # saved, and the robot sets the speaker (Robot.apply_config)
    reply_volume = robot.SOUND.get_volume() if hasattr(robot.SOUND, 'get_volume') else volume
    return jsonify({'message':'volume set', 'volume':reply_volume})
