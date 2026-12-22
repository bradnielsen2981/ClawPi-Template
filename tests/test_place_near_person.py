# Tests place_near_person, and the deliver_colour goal behaviour that chains it after pick_up_colour, with the pretend
# robot from test_avoid_obstacles. The pretend person has legs the lidar sees and a face 1.6 m up that the camera sees
# when it is in view (it goes out of the top of the picture as the robot comes close). Nothing is sent to the robot.
# Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot

HALF_WIDTH, HALF_HEIGHT = math.radians(32.5), math.radians(25) # the camera's view, either side of the middle
FOCAL = 320 / math.tan(HALF_WIDTH)
CAMERA_HEIGHT, FACE_HEIGHT = 0.12, 1.6
LEGS = 0.08              # metres, the radius the lidar sees
ALL_GESTURES = ['open_palm', 'fist', 'pointing_up', 'thumbs_up', 'thumbs_down', 'victory', 'i_love_you']


class HandDetector():
    def __init__(self):
        self.watch_gestures = list(ALL_GESTURES)


class PersonCamera():
    def __init__(self, robot):
        self.robot, self.status = robot, "Running"
        self.on, self.colours = [], []
        self.detectors = {'detect_hand': HandDetector()}
        self.person = None       # (x, y) on the floor
        self.palm = None         # None, or the size of an open palm in the picture
        self.pan = self.tilt = 0
    def get_detectors(self): return list(self.on)
    def set_detectors(self, names): self.on = list(names)
    def add_detector(self, name):
        if name not in self.on: self.on.append(name)
    def remove_detector(self, name):
        if name in self.on: self.on.remove(name)
    def get_detection_colours(self): return list(self.colours)
    def set_detection_colours(self, colours): self.colours = list(colours)
    def set_hand_gestures(self, gestures=None):
        self.detectors['detect_hand'].watch_gestures = list(ALL_GESTURES if gestures is None else gestures)
    def wait_for_detection(self):
        time.sleep(1 / 15)
        data = {}
        if 'detect_face' in self.on:
            data['detect_face'] = self.see_face()
        if 'detect_hand' in self.on:
            watched = 'open_palm' in self.detectors['detect_hand'].watch_gestures
            hands = [{'gesture': 'open_palm', 'size': self.palm}] if self.palm and watched else []
            data['detect_hand'] = {'found': bool(hands), 'hands': hands, 'time': time.time()}
        return data
    def see_face(self):
        if self.person is None:
            return {'found': False, 'time': time.time()}
        x, y, heading = self.robot.where()
        dx, dy = self.person[0] - x, self.person[1] - y
        bearing = (math.atan2(dy, dx) - heading - math.radians(self.pan) + math.pi) % (2 * math.pi) - math.pi
        up = math.atan2(FACE_HEIGHT - CAMERA_HEIGHT, math.hypot(dx, dy)) - math.radians(self.tilt)
        if abs(bearing) > HALF_WIDTH or abs(up) > HALF_HEIGHT:
            return {'found': False, 'time': time.time()}
        face = {'center': (int(320 - FOCAL * math.tan(bearing)), int(240 - FOCAL * math.tan(up)))}
        return {'found': True, 'largest': face, 'faces': [face], 'frame_size': (640, 480), 'time': time.time()}


class PlaceRobot(DrivingRobot):
    def __init__(self):
        super().__init__(5, 5)
        self.CAMERA = PersonCamera(self)
        self.camera_pan, self.camera_tilt = 0, 0
        self.claw, self.put_downs = [], 0
    def set_camera(self, pan=0.0, tilt=0.0, duration=0.5, wait=False):
        self.CAMERA.pan, self.CAMERA.tilt = pan, tilt
    def set_claw(self, amount, duration=0.5, wait=True):
        self.claw.append(amount)
    def put_down(self, duration=0.5):
        self.put_downs += 1
        time.sleep(0.2)
    def place(self, person):
        self.CAMERA.person = person
        self.lidar.boxes[:] = [(*person, LEGS)] if person else []


class PlaceNearPerson(unittest.TestCase):
    def run_it(self, person, start_heading=0, **settings):
        self.robot = robot = PlaceRobot()
        robot._pose[2] = start_heading
        robot.place(person)
        self.addCleanup(robot.stop_task)
        self.data, place = {}, robot.place_near_person
        robot.place_near_person = lambda **kwargs: self.data.update(place(**kwargs))
        return robot.start_routine('place_near_person', **settings)

    def gap(self):
        """How far the robot's middle is from the person's legs."""
        x, y, _ = self.robot.where()
        px, py = self.robot.CAMERA.person
        return math.hypot(px - x, py - y) - LEGS

    def test_puts_it_down_in_front_of_someone(self):
        worker = self.run_it((2.0, 0))
        worker.join(30)
        self.assertFalse(worker.is_alive())
        self.assertEqual((self.data['result'], self.data['found'], self.robot.put_downs), ('placed', True, 1))
        self.assertAlmostEqual(self.gap(), 0.4 + 0.05, delta=0.04) # stopped at 0.4 m, then backed off 5 cm
        self.assertEqual((self.robot.camera_tilt, self.robot.moving, self.robot.CAMERA.on), (0, False, []))

    def test_turns_to_find_someone_behind(self):
        worker = self.run_it((1.5, 1.5), start_heading=math.pi)
        worker.join(40)
        self.assertEqual(self.data.get('result'), 'placed')
        x, y, heading = self.robot.where()
        facing = (math.atan2(1.5 - y, 1.5 - x) - heading + math.pi) % (2 * math.pi) - math.pi
        self.assertLess(abs(math.degrees(facing)), 10)

    def test_hands_it_over_to_an_open_palm(self):
        worker = self.run_it((1.6, 0), release='palm')
        start = time.monotonic()
        while 'detect_hand' not in self.robot.CAMERA.on and time.monotonic() - start < 20:
            time.sleep(0.05)
        self.robot.CAMERA.palm = 0.05 # too far away to count
        time.sleep(1)
        self.assertEqual(self.robot.claw, [])
        self.robot.CAMERA.palm = 0.3
        worker.join(5)
        self.assertEqual((self.data['result'], self.robot.claw, self.robot.put_downs), ('handed over', [1.0], 0))
        self.assertEqual(self.robot.CAMERA.detectors['detect_hand'].watch_gestures, ALL_GESTURES)

    def test_puts_it_down_if_nobody_takes_it(self):
        worker = self.run_it((1.4, 0), release='palm', palm_wait=1)
        worker.join(20)
        self.assertEqual((self.data['result'], self.robot.claw, self.robot.put_downs), ('placed', [], 1))

    def test_time_limit_with_nobody_there(self):
        worker = self.run_it(None, timelimit=2)
        worker.join(5)
        self.assertEqual((worker.is_alive(), self.data['result'], self.data['found']), (False, 'time limit', False))
        self.assertEqual((self.robot.put_downs, self.robot.moving, self.robot.camera_tilt), (0, False, 0))

    def test_stop_while_driving_up(self):
        worker = self.run_it((2.5, 0))
        start = time.monotonic()
        while not (self.robot.moving and self.robot.velocity[0] > 0) and time.monotonic() - start < 10:
            time.sleep(0.02)
        self.robot.stop_task()
        worker.join(2)
        self.assertFalse(worker.is_alive() or self.robot.moving or self.robot.is_shutdown)
        self.assertEqual(self.robot.put_downs, 0)

    def test_refuses(self):
        robot = PlaceRobot()
        for wrong in ({'release': 'drop'}, {'distance': 0.1}, {'distance': 3}):
            with self.assertRaises(ValueError):
                robot.place_near_person(**wrong)
        robot.lidar.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "lidar isn't running"):
            robot.place_near_person()
        robot.CAMERA.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "camera isn't running"):
            robot.place_near_person()


class DeliverColour(unittest.TestCase):
    """The goal behaviour, with the two routines replaced by stand-ins that report what they were asked."""
    def play(self, picked='picked', placed='placed', **settings):
        self.robot = robot = PlaceRobot()
        self.addCleanup(robot.stop_task)
        self.calls = calls = []
        def pick_up_colour(colour, timelimit):
            calls.append(('pick_up_colour', colour))
            time.sleep(0.1)
            return {'result': picked, 'holding': picked == 'picked'}
        def place_near_person(timelimit, release):
            calls.append(('place_near_person', release))
            time.sleep(0.1)
            return {'result': placed}
        robot.pick_up_colour, robot.place_near_person = pick_up_colour, place_near_person
        self.worker = robot.play_behaviours([('deliver_colour', settings)])
        self.worker.join(3)
        self.assertFalse(self.worker.is_alive()) # a goal: finished when act() gets to its end

    def test_picks_up_then_delivers(self):
        self.play(colour='green', release='palm')
        self.assertEqual(self.calls, [('pick_up_colour', 'green'), ('place_near_person', 'palm')])

    def test_stops_if_it_cannot_pick_it_up(self):
        self.play(picked='missed')
        self.assertEqual(self.calls, [('pick_up_colour', 'red')])

    def test_ends_if_nobody_is_found(self):
        self.play(placed='time limit')
        self.assertEqual(self.calls, [('pick_up_colour', 'red'), ('place_near_person', 'put_down')])

    def test_refuses(self):
        with self.assertRaises(ValueError):
            PlaceRobot().play_behaviours([('deliver_colour', {'release': 'drop'})])


if __name__ == '__main__':
    unittest.main()
