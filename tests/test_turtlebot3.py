import math
import sys
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from component.turtlebot3 import TurtleBot3Burger, read_encoders, set_velocity, stop


class FakeRobot:
    def __init__(self):
        self.serial = Mock()
        self.stopped = threading.Event()
        self.left = Mock()
        self.right = Mock()
        self.right.setVelocity.side_effect = self._mark_stop
        self.devices = {
            "left wheel motor": self.left,
            "right wheel motor": self.right,
            "left wheel sensor": Mock(**{"getValue.return_value": 1.25}),
            "right wheel sensor": Mock(**{"getValue.return_value": -2.5}),
        }

    def getDevice(self, name):
        return self.devices[name]

    def _mark_stop(self, velocity):
        if velocity == 0.0:
            self.stopped.set()


class TurtleBot3Tests(unittest.TestCase):
    def setUp(self):
        self.hardware = FakeRobot()
        self.module = SimpleNamespace(init_robot=Mock(return_value=self.hardware))
        modules = patch.dict(sys.modules, robot_wrapper=self.module)
        modules.start()
        self.addCleanup(modules.stop)

    def open_robot(self, **settings):
        config = {"max_linear_x": 0.10, "max_angular_z": 1.0, "command_timeout": 0.5}
        robot = TurtleBot3Burger(**(config | settings))
        self.addCleanup(robot.close)
        self.hardware.stopped.clear()
        return robot

    def velocities(self):
        return tuple(motor.setVelocity.call_args.args[0] for motor in (
            self.hardware.left, self.hardware.right
        ))

    def test_processes_convert_velocity_read_encoders_and_stop(self):
        robot = self.open_robot()
        self.assertEqual(self.velocities(), (0.0, 0.0))
        self.assertTrue(set_velocity(robot, linear_x=0.05, angular_z=0.25))
        left, right = self.velocities()
        self.assertAlmostEqual(left, (0.05 - 0.02) / 0.033)
        self.assertAlmostEqual(right, (0.05 + 0.02) / 0.033)
        self.assertEqual(read_encoders(robot), {"left_rad": 1.25, "right_rad": -2.5})
        self.assertTrue(stop(robot))
        self.assertEqual(self.velocities(), (0.0, 0.0))

    def test_failed_encoder_read_rejects_further_reads(self):
        robot = self.open_robot()
        encoder = self.hardware.devices["left wheel sensor"]
        encoder.getValue.side_effect = ValueError("No response received from sensor")
        with self.assertRaises(ValueError):
            read_encoders(robot)
        with self.assertRaisesRegex(RuntimeError, "Restart"):
            read_encoders(robot)
        encoder.getValue.assert_called_once_with()

    def test_limits_forward_reverse_and_turn_commands(self):
        robot = self.open_robot()
        robot.set_velocity(99.0, 0.0)
        self.assertEqual(self.velocities(), (0.10 / 0.033,) * 2)
        robot.set_velocity(-99.0, 0.0)
        self.assertEqual(self.velocities(), (-0.10 / 0.033,) * 2)
        robot.set_velocity(0.0, -99.0)
        self.assertEqual(self.velocities(), (0.08 / 0.033, -0.08 / 0.033))

    def test_wheel_limit_preserves_the_ratio_between_wheels(self):
        robot = self.open_robot(max_linear_x=0.22, max_angular_z=2.84)
        robot.set_velocity(0.22, 1.0)
        left, right = self.velocities()
        self.assertAlmostEqual(right, 6.67)
        self.assertAlmostEqual(left / right, (0.22 - 0.08) / (0.22 + 0.08))

    def test_nonfinite_velocity_is_rejected_before_writing(self):
        robot = self.open_robot()
        for value in (math.inf, -math.inf, math.nan):
            for command in ((value, 0.0), (0.0, value)):
                with self.subTest(command=command), self.assertRaises(ValueError):
                    robot.set_velocity(*command)
        self.hardware.left.setVelocity.assert_called_once_with(0.0)
        self.hardware.right.setVelocity.assert_called_once_with(0.0)

    def test_invalid_configuration_does_not_open_serial(self):
        for settings in ((0.0, 1.0, 0.5), (0.1, 3.0, 0.5), (0.1, 1.0, math.nan),
                         (0.1, 1.0, 0.0), (math.inf, 1.0, 0.5)):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                TurtleBot3Burger(*settings)
        self.module.init_robot.assert_not_called()

    def test_watchdog_stops_without_any_more_calls(self):
        robot = self.open_robot(command_timeout=0.05)
        robot.set_velocity(0.05, 0.0)
        self.assertTrue(self.hardware.stopped.wait(2.0))
        self.assertEqual(self.velocities(), (0.0, 0.0))
        robot.set_velocity(0.05, 0.0)
        self.assertGreater(self.velocities()[0], 0.0)

    def test_new_command_replaces_previous_deadline(self):
        robot = self.open_robot(command_timeout=10.0)
        with patch("component.turtlebot3.time", SimpleNamespace(monotonic=lambda: 100.0)):
            robot.set_velocity(0.05, 0.0)
            self.assertEqual(robot._deadline, 110.0)
        with patch("component.turtlebot3.time", SimpleNamespace(monotonic=lambda: 105.0)):
            robot.set_velocity(0.05, 0.0)
            self.assertEqual(robot._deadline, 115.0)
            robot.set_velocity(0.0, 0.0)
            self.assertIsNone(robot._deadline)

    def test_partial_velocity_write_attempts_to_stop_both_wheels(self):
        robot = self.open_robot()
        self.hardware.right.setVelocity.side_effect = [OSError("write failed"), None]
        with self.assertRaisesRegex(OSError, "write failed"):
            robot.set_velocity(0.05, 0.0)
        self.assertEqual(self.velocities(), (0.0, 0.0))
        self.hardware.right.setVelocity.side_effect = None

    def test_failed_stop_still_writes_other_wheel_and_retries(self):
        robot = self.open_robot()
        robot.set_velocity(0.05, 0.0)
        zeros = self.hardware.right.setVelocity.call_count
        self.hardware.left.setVelocity.side_effect = [OSError("write failed"), None, None]
        with robot._condition:
            with self.assertRaisesRegex(OSError, "write failed"):
                robot.stop()
            self.hardware.right.setVelocity.assert_called_with(0.0)
            self.hardware.stopped.clear()
        self.assertTrue(self.hardware.stopped.wait(2.0))
        self.assertEqual(self.hardware.right.setVelocity.call_count, zeros + 2)
        self.assertEqual(self.velocities(), (0.0, 0.0))

    def test_close_stops_and_releases_serial(self):
        robot = self.open_robot()
        robot.set_velocity(0.05, 0.0)
        robot.close()
        robot.close()
        self.assertEqual(self.velocities(), (0.0, 0.0))
        self.hardware.serial.close.assert_called_once_with()
        with self.assertRaisesRegex(RuntimeError, "closed"):
            robot.set_velocity(0.05, 0.0)

    def test_failed_startup_closes_serial(self):
        del self.hardware.devices["right wheel sensor"]
        with self.assertRaises(KeyError):
            self.open_robot()
        self.assertEqual(self.velocities(), (0.0, 0.0))
        self.hardware.serial.close.assert_called_once_with()
