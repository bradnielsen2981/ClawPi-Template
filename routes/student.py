# YOUR FLASK CODE ----------------------------------------------------------------------
# Add your own routes here. Each one is a web address the dashboard (or your browser) can call.
#
#   @bp.route('/my_route', methods=['GET','POST'])   <- the address, e.g. http://robot:5000/my_route
#   def my_route():
#       robot = get_robot()                          <- the robot, or None if it isn't loaded
#       if not robot:
#           return jsonify({'message':'robot not loaded'})
#       robot.move_forward(...)                      <- anything in robot.py / interfaces/robotinterface.py
#       return jsonify({'message':'done'})           <- the reply the browser gets
#
# Use `bp.route` (not app.route) in this file. Every route needs a different function name.
# Log with current_app.logger.info('...') - it goes to logs/flask.log.

from flask import Blueprint, request, jsonify, current_app
from routes.shared import get_robot

bp = Blueprint('student', __name__)


# Look Down
@bp.route('/look_down', methods=['GET','POST'])
def look_down():
    current_app.logger.info('Looking Down')
    robot = get_robot()
    if robot:
        pass #robot.SOUND.say("Looking Down")
    return jsonify({'message':'look down'})

# Start the automated search (robot_behaviours/automated_search.py). start_task runs it on its own thread, so this request returns
# straight away and the dashboard's Stop button still works while it runs.
@bp.route('/start_automated_search', methods=['GET','POST'])
def start_automated_search():
    robot = get_robot()
    if not robot:
        return jsonify({'message':'robot not loaded'})
    robot.start_task('automated_search')
    return jsonify({'message':'automated search started'})
