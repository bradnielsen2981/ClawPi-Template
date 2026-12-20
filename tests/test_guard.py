# Tests guard with the pretend robot and room from test_avoid_obstacles, and a box that moves about.
# Nothing is sent to the real robot. Run from the project folder:   python3 -m unittest discover tests
import math, os, sys, time, unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_avoid_obstacles import DrivingRobot
from clawpiinterface import EMOTIONS

class Guard(unittest.TestCase):
    def guard(self, half_size=3, **settings):
        self.robot = robot = DrivingRobot(half_size, half_size)
        robot.beep, robot.set_led_colour, robot.show_emotion, robot.stop_emotion = [mock.Mock() for _ in range(4)]
        self.addCleanup(robot.stop_task)
        self.data, guard = {}, robot.guard
        robot.guard = lambda **kwargs: self.data.update(guard(**kwargs))
        return robot.start_routine('guard', **settings)

    def place(self, degrees, distance=0.5):
        """Puts the box in a direction, counted from where the robot faced at the start (positive = left)."""
        angle = math.radians(degrees)
        self.robot.lidar.boxes[:] = [(distance * math.cos(angle), distance * math.sin(angle), 0.06)]

    def off(self, degrees):
        """How far from facing that direction it is, in degrees (positive = the direction is to its left)."""
        return (degrees - math.degrees(self.robot.where()[2]) + 180) % 360 - 180

    def leds(self):
        return self.robot.set_led_colour.call_args

    def test_turns_to_face_it(self):
        for degrees in (70, -70, 170):
            with self.subTest(degrees=degrees):
                self.guard()
                self.place(degrees)
                time.sleep(0.5)
                self.assertGreater(self.robot.where()[2] * degrees, 0) # the short way round
                time.sleep(4.5)
                self.assertLess(abs(self.off(degrees)), 14)
                self.assertFalse(self.robot.moving)
                self.robot.stop_task()

    def test_faces_someone_walking_round_it(self):
        worker = self.guard()
        start, worst = time.monotonic(), 0
        while (t := time.monotonic() - start) < 12: # all the way round
            self.place(t * 30)
            worst = max(worst, abs(self.off(t * 30)))
            time.sleep(0.02)
        self.assertLess(worst, 45)
        self.assertEqual(self.robot.beep.call_count, 1) # one intruder, however long it stays
        self.assertLess(math.hypot(*self.robot.where()[:2]), 0.001) # it only turned
        self.assertTrue(worker.is_alive())

    def test_alarm(self):
        worker = self.guard(timelimit=4)
        time.sleep(0.4)
        self.assertFalse(self.robot.moving or self.robot.beep.called)
        self.place(40)
        time.sleep(0.4)
        self.assertEqual((self.robot.beep.call_count, self.leds()), (1, mock.call('red')))
        self.robot.show_emotion.assert_called_once_with('evil', seconds=0)
        self.assertIn('evil', EMOTIONS) # show_emotion() fails for a face it doesn't know
        self.robot.stop_emotion.assert_not_called()
        self.robot.lidar.boxes.clear() # only for a moment
        time.sleep(0.4)
        self.assertFalse(self.robot.moving)
        self.place(0)
        time.sleep(0.4)
        self.assertEqual(self.robot.beep.call_count, 1)
        self.robot.lidar.boxes.clear()
        time.sleep(1.4)
        self.assertEqual(self.leds(), mock.call()) # off
        self.robot.stop_emotion.assert_called_once_with()
        self.place(0)
        worker.join(4)
        self.assertEqual((worker.is_alive(), self.data['result'], self.data['intruders']), (False, 'time limit', 2))
        self.assertEqual(self.leds(), mock.call())

    def test_without_the_alarm(self):
        self.guard(alarm=False)
        self.place(40)
        time.sleep(0.4)
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        time.sleep(0.2)
        self.assertFalse(self.robot.beep.called or self.robot.set_led_colour.called or self.robot.show_emotion.called
                         or self.robot.stop_emotion.called)

    def test_ignores_things_further_away(self):
        self.guard(radius=40)
        self.place(90)
        time.sleep(0.6)
        self.assertFalse(self.robot.moving or self.robot.beep.called)

    def test_lidar_stops_working(self):
        worker = self.guard()
        self.place(170)
        time.sleep(0.4)
        self.assertTrue(self.robot.moving)
        self.robot.lidar.broken = True
        time.sleep(0.2)
        self.assertFalse(self.robot.moving)
        worker.join(3)
        self.assertEqual((worker.is_alive(), self.data['result'], self.robot.is_shutdown), (False, 'no lidar readings', False))

    def test_stop_and_pause(self):
        worker = self.guard()
        self.place(170)
        time.sleep(0.4)
        self.robot.pause()
        time.sleep(0.2)
        self.assertFalse(self.robot.moving)
        self.robot.resume()
        time.sleep(0.3)
        self.assertTrue(self.robot.moving)
        self.robot.stop_task()
        worker.join(1)
        self.assertFalse(worker.is_alive() or self.robot.moving or self.robot.is_shutdown)
        self.assertEqual(self.leds(), mock.call()) # off

    def test_refuses(self):
        robot = DrivingRobot()
        with self.assertRaises(ValueError):
            robot.guard(radius=0)
        robot.lidar.status = "Fail"
        with self.assertRaisesRegex(RuntimeError, "lidar isn't running"):
            robot.guard()


if __name__ == '__main__':
    unittest.main()
