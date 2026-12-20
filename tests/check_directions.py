# Checks which way the robot's sensors, wheels and claw really go (Phase 0.7 of ROUTINES_PLAN.md).
# THE ROBOT MOVES: put it on the floor with a metre of space all round, and shut it down on the dashboard first.
# Run this file with F5. Write the answers at the top of robot_routines/routine_tools.py.
import os, sys, time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from robot import Robot

def ask(question):
    return input(question + ' ').strip()

if __name__ == '__main__':
    ROBOT = Robot()
    results = []
    try:
        ROBOT.LIDAR # starts it
        time.sleep(2)
        for place in ('in front of', 'to the LEFT of'):
            ask(f"Put a box about 30 cm {place} the robot, with nothing else close, then press Enter.")
            readings = {side: getattr(ROBOT, f'get_distance_{side}')() for side in ('ahead', 'left', 'right', 'behind')}
            results.append(f"box {place} the robot: {readings}")
            print(results[-1])
        ask("Take the box away, then press Enter. The robot will slide for 1 second.")
        ROBOT.move_sideways(1, 'left')
        results.append("move_sideways('left') went: " + ask("Which way did it slide, seen from behind it?"))
        ask("Press Enter. The robot will turn on the spot for 1 second.")
        ROBOT.move(1, angular_z=0.5)
        results.append("positive angular_z turned: " + ask("Which way did it turn, left or right?"))
        ask("Put a 3 cm block where the claw can close on it, then press Enter.")
        ROBOT.open_claw()
        ROBOT.pick_up()
        results.append("pick_up() gripped the block: " + ask("Did it lift the block?"))
        ROBOT.put_down()
        results.append("put_down() let go of it: " + ask("Did it put the block down?"))
    finally:
        ROBOT.shutdown()
        print("\nResults:\n" + "\n".join(results))
