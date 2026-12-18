import math
import queue
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from component.turtlebot3 import (
    TurtleBot3Burger,
    read_encoders,
    read_imu,
    read_lidar,
    set_velocity,
    stop,
)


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

    def test_imu_returns_native_counts_and_uses_radians(self):
        self.hardware.devices.update({
            "accelerometer": Mock(**{"getValues.return_value": [1, -2, 16384]}),
            "gyro": Mock(**{"getValues.return_value": [0.25, -0.5, 1.0]}),
            "inertial unit": Mock(**{"getRollPitchYaw.return_value": [90, 0, -180]}),
        })
        robot = self.open_robot()
        self.assertEqual(read_imu(robot), {
            "acceleration_raw": [1, -2, 16384],
            "angular_velocity_rad_s": [0.25, -0.5, 1.0],
            "rpy_rad": [math.pi / 2, 0.0, -math.pi],
        })
        self.assertEqual(read_encoders(robot), {"left_rad": 1.25, "right_rad": -2.5})

    def test_invalid_imu_reply_blocks_further_sensor_reads_but_allows_stop(self):
        self.hardware.devices.update({
            "accelerometer": Mock(**{"getValues.return_value": [1, 2]}),
            "gyro": Mock(**{"getValues.return_value": [0.0, 0.0, 0.0]}),
            "inertial unit": Mock(**{"getRollPitchYaw.return_value": [0.0, 0.0, 0.0]}),
        })
        robot = self.open_robot()
        with self.assertRaisesRegex(ValueError, "three finite values"):
            read_imu(robot)
        with self.assertRaisesRegex(RuntimeError, "Restart"):
            read_encoders(robot)
        self.assertTrue(stop(robot))

    def test_lidar_is_optional_and_a_failed_open_can_be_retried(self):
        robot = self.open_robot()
        with patch.object(self.hardware, "getDevice", side_effect=OSError("port missing")):
            with self.assertRaisesRegex(OSError, "port missing"):
                read_lidar(robot)
        self.assertTrue(set_velocity(robot, 0.05, 0.0))
        self.assertTrue(stop(robot))
        chunks = queue.Queue()

        def read_empty(_size):
            try:
                return chunks.get(timeout=0.01)
            except queue.Empty:
                return b""

        serial = Mock(read=Mock(side_effect=read_empty))
        self.hardware.devices["LDS-01"] = SimpleNamespace(serial=serial)
        self.assertIsNone(read_lidar(robot)["ranges_m"])
        robot.close()
        serial.close.assert_called_once_with()

    def test_lidar_resynchronizes_and_only_returns_a_complete_scan(self):
        chunks = queue.Queue()

        def read_chunk(_size):
            try:
                return chunks.get(timeout=0.01)
            except queue.Empty:
                return b""

        def packet(segment):
            frame = bytearray([0xFA, 0xA0 + segment, 0, 0])
            for sample in range(6):
                index = segment * 6 + sample
                distance = 0 if index == 179 else 1000 + index
                frame.extend(b"\0\0" + distance.to_bytes(2, "little") + b"\0\0")
            return bytes(frame + b"\x12\x34")

        serial = Mock(read=Mock(side_effect=read_chunk))
        self.hardware.devices["LDS-01"] = SimpleNamespace(serial=serial)
        robot = self.open_robot()
        chunks.put(b"noise" + packet(58) + packet(59))
        self.assertIsNone(read_lidar(robot)["ranges_m"])
        for segment in range(60):
            data = packet(segment)
            chunks.put(data[:7])
            chunks.put(data[7:])

        deadline = time.monotonic() + 2.0
        while (scan := read_lidar(robot))["ranges_m"] is None and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertEqual(scan["angle_min_deg"], 0)
        self.assertEqual(scan["angle_increment_deg"], 1)
        ranges = scan["ranges_m"]
        self.assertEqual(len(ranges), 360)
        self.assertEqual(ranges[0], 1.359)
        self.assertIsNone(ranges[180])
        self.assertEqual(ranges[359], 1.0)
        with patch("component.turtlebot3.LIDAR_SCAN_MAX_AGE", 0):
            self.assertIsNone(read_lidar(robot)["ranges_m"])
        robot.close()
        self.assertEqual([call.args for call in serial.write.call_args_list], [(b"b",), (b"e",)])
        serial.close.assert_called_once_with()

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
