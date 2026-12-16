# The Configure Robot page (admin users only) and its Detector Settings and General Settings cards.
# Settings are saved in the database's config table (interfaces/configinterface.py) and applied to the robot as
# soon as they change. They can be changed while the robot is off: they are used the next time it loads.
# (The page's other cards have their own files: camera.py, voice.py and colour_calibration.py.)

from flask import Blueprint, request, jsonify, render_template, redirect, session
from routes.shared import get_robot, is_admin, admin_only, CONFIG

bp = Blueprint('config', __name__)


@bp.route('/config', methods=['GET'])
def config():
    if not 'userid' in session:
        return redirect('/')
    if not is_admin():
        return redirect('/dashboard')
    return render_template('config.html', robot_loaded=1 if get_robot() else 0, is_admin=True,
                           settings={kind: CONFIG.all(kind) for kind in ('interface', 'detector', 'general')})

@bp.route('/config_values', methods=['GET'])
def config_values():
    refused = admin_only()
    if refused:
        return refused
    kind = request.args.get('type') or None
    return jsonify({'settings':CONFIG.all(kind)})

@bp.route('/set_config', methods=['POST'])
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

@bp.route('/reset_config', methods=['POST'])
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
