# What every route file needs: the database, the saved settings, the robot, and the admin check.
#
# The robot is made when someone presses Load Robot and thrown away at Shutdown, so it can't be an ordinary
# variable that other files import (they would keep the old value). Always ask for it with get_robot():
#
#     robot = get_robot()
#     if not robot:
#         return jsonify({'message':'robot not loaded'})
#     robot.move_forward(...)
#
# Keep it in a local variable like this for the rest of the route: if someone presses Shutdown while the route is
# running, your `robot` still works until the route ends.

import threading, time
from flask import session, request, jsonify, current_app
from interfaces.databaseinterface import Database
from interfaces.configinterface import Config
from robot import Robot

DATABASE = Database("databases/test.db") # logs to logs/database.log
CONFIG = Config(DATABASE) # saved settings in the database's config table (logs/config.log), see the Configure Robot page

_robot = None            # use get_robot(), load_robot() and shutdown_robot(), never this directly
_shutdown_reason = None  # why the robot last shut itself down (e.g. a routine crashed), shown on the dashboard
_robot_lock = threading.Lock() # so two browsers pressing Load at once can't make two robots


#---THE ROBOT-------------------------------------------------------------------------
def get_robot():
    """
    The robot, or None if it isn't loaded. A robot that has shut itself down (see
    RobotInterface.emergency_shutdown) is forgotten here, so Load Robot makes a new one.
    """
    global _robot, _shutdown_reason
    robot = _robot
    if robot is not None and robot.is_shutdown:
        with _robot_lock:
            if _robot is robot:
                _shutdown_reason = robot.shutdown_reason
                _robot = None
        return None
    return robot

def load_robot():
    """Makes the robot if it isn't loaded (takes a few seconds). Returns it."""
    global _robot, _shutdown_reason
    with _robot_lock:
        if _robot is None or _robot.is_shutdown:
            current_app.logger.info('Loading Robot')
            _shutdown_reason = None
            _robot = Robot(DATABASE, CONFIG)
            time.sleep(3) # the camera and sensors take a moment to start
        return _robot

def shutdown_robot():
    """Stops the robot safely (motors, mapping, lidar, camera, ROS connection) and forgets it."""
    global _robot
    with _robot_lock:
        robot, _robot = _robot, None
    if robot is not None:
        robot.shutdown()
        time.sleep(0.5)

def shutdown_reason():
    """Why the robot last shut itself down, or None."""
    return _shutdown_reason


#---WHO IS LOGGED IN------------------------------------------------------------------
def is_admin():
    return session.get('permission') == 'admin'

def admin_only():
    """None for an admin, otherwise the reply to send back. Use it at the top of a route:

        refused = admin_only()
        if refused:
            return refused
    """
    if is_admin():
        return None
    current_app.logger.warning(f"{request.endpoint} refused for {request.remote_addr}: not an admin")
    return jsonify({'message':'admin permission required'}), 403
