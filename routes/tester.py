# The Robot Tester card on the Dashboard: play a routine from the robot_routines folder by itself, or
# behaviours from the robot_behaviours folder together in a chosen order of importance.
# The card is templates/parts/tester_card.html and static/js/tester_card.js. Its Pause and Resume buttons use /pause and
# /resume, and the Movement card's Stop uses /stop (all in routes/dashboard.py).

import json
from flask import Blueprint, request, jsonify, current_app
from routes.shared import get_robot
from interfaces.codefinder import describe_function, describe_settings, convert_settings
import robot_routines, robot_behaviours

bp = Blueprint('tester', __name__)


def tester_lists():
    """What is in the folders: the routines and behaviours with their settings, and the files that couldn't be used."""
    routines = []
    for name in robot_routines.Routines.ROUTINES:
        function = getattr(robot_routines.Routines, name)
        routines.append({'name': name, 'description': describe_function(function)[0],
                         'settings': describe_settings(function)})
    behaviours = [{'name': name, 'description': cls.about(), 'settings': describe_settings(cls.setup),
                   'goal': cls.is_goal(), 'uses_wheels': cls.uses_wheels}
                  for name, cls in sorted(robot_behaviours.BEHAVIOURS.items(), # the order to start with
                                          key=lambda item: (item[1].is_goal(), item[1].priority, item[0]))]
    errors = [{'folder': folder, **error} for folder, module in (('robot_routines', robot_routines),
                                                                 ('robot_behaviours', robot_behaviours))
              for error in module.ERRORS]
    return {'routines': routines, 'behaviours': behaviours, 'errors': errors}

@bp.route('/tester/list', methods=['GET'])
def tester_list():
    return jsonify(tester_lists())

# Read the files in the folders again. Refused while something is running.
@bp.route('/tester/reload', methods=['POST'])
def tester_reload():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    if not robot.reload_files():
        return jsonify({'message':'Stop the robot before reloading', **robot.run_state()})
    current_app.logger.info('routines and behaviours reloaded')
    return jsonify({'message':'reloaded', **tester_lists(), **robot.run_state()})

# Play a routine, or some behaviours together. Form fields:
#   mode=routines:    name, and settings (JSON: {setting: what was typed})
#   mode=behaviours:  behaviours (JSON, most important first: [{"name": ..., "settings": {...}}])
@bp.route('/tester/play', methods=['POST'])
def tester_play():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    if robot.is_busy:
        return jsonify({'message':'Something is already running: press Stop first', **robot.run_state()})
    try:
        if request.form.get('mode') == 'behaviours':
            chosen = [behaviour_choice(choice) for choice in read_json('behaviours', list)]
            current_app.logger.info(f'playing behaviours {chosen}')
            started = robot.play_behaviours(chosen)
        else:
            name = request.form.get('name', '')
            if name not in robot.ROUTINES:
                raise ValueError(f'There is no routine called {name}')
            function = getattr(robot_routines.Routines, name)
            settings = convert_settings(describe_settings(function), read_json('settings', dict))
            current_app.logger.info(f'playing {name} {settings}')
            started = robot.start_routine(name, **settings)
    except ValueError as e:
        return jsonify({'message':str(e)}), 400
    return jsonify({'message':'playing' if started else 'Stop was pressed', **robot.run_state()})

def read_json(field, kind):
    """A form field holding JSON. Raises ValueError if it isn't the kind (list or dict) expected."""
    try:
        value = json.loads(request.form.get(field) or 'null')
    except ValueError:
        value = None
    if value is None:
        value = kind()
    if not isinstance(value, kind):
        raise ValueError("The settings couldn't be read")
    return value

def behaviour_choice(choice):
    """{"name", "settings"} from the page -> (name, settings ready to use)."""
    name = choice.get('name') if isinstance(choice, dict) else None
    if name not in robot_behaviours.BEHAVIOURS:
        raise ValueError(f'There is no behaviour called {name}')
    typed = choice.get('settings') or {}
    if not isinstance(typed, dict):
        raise ValueError("The settings couldn't be read")
    try:
        return name, convert_settings(describe_settings(robot_behaviours.BEHAVIOURS[name].setup), typed)
    except ValueError as e:
        raise ValueError(f"{name.replace('_', ' ')}: {e}")
