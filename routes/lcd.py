# The LCD Screen card on the Dashboard (static/js/lcd_card.js): put a face on the robot's screen, show a message
# over it, or clear it. The screen can't be asked what it shows, so /lcd_status reports what was last sent.

from flask import Blueprint, request, jsonify, current_app
from routes.shared import get_robot

bp = Blueprint('lcd', __name__)

MESSAGE_SECONDS = (2, 30) # shortest and longest a message can stay on the screen


@bp.route('/lcd_status', methods=['GET'])
def lcd_status():
    robot = get_robot()
    if not robot:
        return jsonify({'loaded':False})
    return jsonify(dict(robot.lcd_state(), loaded=True))

# A face, kept on the screen until Stop or another face. emotion=stop clears the screen.
@bp.route('/lcd_face', methods=['POST'])
def lcd_face():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    emotion = request.form.get('emotion', '')
    if emotion == 'stop':
        robot.stop_emotion()
        return jsonify(dict(robot.lcd_state(), message='screen cleared'))
    try:
        robot.show_emotion(emotion, seconds=0)
    except ValueError as error:
        return jsonify({'message':str(error)}), 400
    current_app.logger.info(f'LCD face: {emotion}')
    return jsonify(dict(robot.lcd_state(), message=f'showing {emotion}'))

# A message over a face, for a few seconds
@bp.route('/lcd_message', methods=['POST'])
def lcd_message():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    text = request.form.get('text', '').strip()
    if not text:
        return jsonify({'message':'type a message first'}), 400
    try:
        seconds = min(MESSAGE_SECONDS[1], max(MESSAGE_SECONDS[0], float(request.form.get('seconds', 6))))
        robot.show_lcd_text(text, emotion=request.form.get('emotion') or 'happy', duration=seconds)
    except ValueError as error:
        return jsonify({'message':str(error)}), 400
    current_app.logger.info(f'LCD message for {seconds:g} s')
    return jsonify(dict(robot.lcd_state(), message='message shown'))
