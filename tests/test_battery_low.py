# Tests the low battery warning with made-up voltages: no ROS connection is made and nothing moves.
# Run from the project folder:   python3 -m unittest discover tests
import os, sys, types, unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import interfaces.robotinterface # adds the interfaces folder to the path
import clawpiinterface
from clawpiinterface import ClawPi


class BatteryLow(unittest.TestCase):
    def setUp(self):
        self.robot = ClawPi.__new__(ClawPi) # without __init__, which connects to the robot
        self.robot.battery_low, self.robot._battery_low_since = False, None
        self.robot.hardware_logger = mock.Mock()
        self.now = 100.0

    def report(self, volts, seconds=1):
        """The board reports this voltage once a second for this many seconds."""
        for _ in range(seconds):
            self.now += 1
            with mock.patch.object(clawpiinterface.time, 'monotonic', return_value=self.now):
                self.robot._on_battery(types.SimpleNamespace(data=int(volts * 1000)))
        return self.robot.battery_low

    def test_short_dips_do_not_warn(self):
        for _ in range(5):
            self.assertFalse(self.report(6.8, 8))
            self.assertFalse(self.report(7.1, 2))

    def test_warns_once_and_ends_when_charged(self):
        self.assertTrue(self.report(6.9, 12))
        self.assertTrue(self.report(7.1, 5)) # above LOW_BATTERY but not yet BATTERY_OK
        self.assertTrue(self.report(6.9, 30))
        self.assertEqual(self.robot.hardware_logger.warning.call_count, 1)
        self.assertFalse(self.report(8.2))


if __name__ == '__main__':
    unittest.main()
