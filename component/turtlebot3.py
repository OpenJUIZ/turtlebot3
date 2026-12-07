"""OpenJUIZ component for a TurtleBot3 Burger with the NoROS OpenCR firmware."""

import atexit
import logging
import math
import threading
import time

from juiz import juiz_container, juiz_container_process


WHEEL_RADIUS = 0.033  # m
WHEEL_SEPARATION = 0.160  # m
MAX_WHEEL_SPEED = 6.67  # rad/s, robot_wrapper.Motor input range
MAX_LINEAR_SPEED = 0.22  # m/s
MAX_ANGULAR_SPEED = 2.84  # rad/s
SERIAL_TIMEOUT = 0.05  # s per read/write
STOP_RETRY_INTERVAL = 0.1  # s
LOGGER = logging.getLogger(__name__)


class TurtleBot3Burger:
    def __init__(self, max_linear_x: float, max_angular_z: float, command_timeout: float):
        if not 0.0 < max_linear_x <= MAX_LINEAR_SPEED:
            raise ValueError(f"max_linear_x must be in (0, {MAX_LINEAR_SPEED}] m/s")
        if not 0.0 < max_angular_z <= MAX_ANGULAR_SPEED:
            raise ValueError(f"max_angular_z must be in (0, {MAX_ANGULAR_SPEED}] rad/s")
        if not 0.0 < command_timeout <= threading.TIMEOUT_MAX:
            raise ValueError("command_timeout must be a positive finite duration in seconds")

        # Import lazily so loading the component manifest requires no serial hardware.
        from robot_wrapper import init_robot

        self._max_linear_x = max_linear_x
        self._max_angular_z = max_angular_z
        self._command_timeout = command_timeout
        self._condition = threading.Condition()
        self._deadline = None
        self._closed = False
        self._motors = []
        robot = init_robot()
        self._serial = robot.serial
        try:
            self._serial.timeout = SERIAL_TIMEOUT
            self._serial.write_timeout = SERIAL_TIMEOUT
            for side in ("left", "right"):
                self._motors.append(robot.getDevice(f"{side} wheel motor"))
            with self._condition:
                self._stop_locked()
            self._encoders = {
                "left_rad": robot.getDevice("left wheel sensor"),
                "right_rad": robot.getDevice("right wheel sensor"),
            }
            self._watchdog = threading.Thread(target=self._watch_commands, daemon=True)
            self._watchdog.start()
        except BaseException:
            self._close_serial()
            raise

    def set_velocity(self, linear_x: float, angular_z: float) -> None:
        if not math.isfinite(linear_x) or not math.isfinite(angular_z):
            raise ValueError("linear_x and angular_z must be finite")

        linear_x = max(-self._max_linear_x, min(self._max_linear_x, linear_x))
        angular_z = max(-self._max_angular_z, min(self._max_angular_z, angular_z))
        turn = angular_z * WHEEL_SEPARATION / 2.0
        left = (linear_x - turn) / WHEEL_RADIUS
        right = (linear_x + turn) / WHEEL_RADIUS
        scale = MAX_WHEEL_SPEED / max(MAX_WHEEL_SPEED, abs(left), abs(right))

        with self._condition:
            self._require_open()
            if left == right == 0.0:
                self._stop_locked()
                return
            self._deadline = time.monotonic() + self._command_timeout
            self._condition.notify()
            try:
                self._motors[0].setVelocity(left * scale)
                self._motors[1].setVelocity(right * scale)
            except Exception:
                try:
                    self._stop_locked()
                except Exception:
                    LOGGER.exception("Could not stop after a failed velocity command")
                raise

    def stop(self) -> None:
        with self._condition:
            self._require_open()
            self._stop_locked()

    def read_encoders(self) -> dict[str, float]:
        with self._condition:
            self._require_open()
            if self._encoders is None:
                raise RuntimeError("Restart TurtleBot3 after an encoder read failure")
            try:
                return {name: sensor.getValue() for name, sensor in self._encoders.items()}
            except Exception:
                # A late reply contains no sensor ID and could be read as the
                # other wheel's position by a subsequent request.
                self._encoders = None
                raise

    def close(self) -> None:
        try:
            with self._condition:
                if self._closed:
                    return
                self._closed = True
                try:
                    self._stop_locked()
                finally:
                    self._close_serial()
        finally:
            self._watchdog.join()

    def _require_open(self) -> None:
        if self._closed:
            raise RuntimeError("TurtleBot3 is closed")

    def _close_serial(self) -> None:
        # The upstream Motor destructor sends zero as well, so release motors
        # while the serial port is still open.
        self._motors.clear()
        self._serial.close()

    def _stop_locked(self) -> None:
        try:
            try:
                self._motors[0].setVelocity(0.0)
            finally:
                self._motors[1].setVelocity(0.0)
        except Exception:
            self._deadline = time.monotonic() + STOP_RETRY_INTERVAL
            raise
        else:
            self._deadline = None
        finally:
            self._condition.notify()

    def _watch_commands(self) -> None:
        with self._condition:
            while not self._closed:
                if self._deadline is None:
                    self._condition.wait()
                    continue
                remaining = self._deadline - time.monotonic()
                if remaining > 0.0:
                    self._condition.wait(remaining)
                    continue
                try:
                    self._stop_locked()
                except Exception:
                    LOGGER.exception("Could not stop TurtleBot3 after command timeout")


@juiz_container
def turtlebot3_burger(
    max_linear_x: float = 0.10,
    max_angular_z: float = 1.0,
    command_timeout: float = 0.5,
) -> TurtleBot3Burger:
    """Open and control one TurtleBot3 Burger."""
    robot = TurtleBot3Burger(max_linear_x, max_angular_z, command_timeout)
    atexit.register(robot.close)
    return robot


@juiz_container_process(container_type="turtlebot3_burger")
def set_velocity(robot, linear_x: float = 0.0, angular_z: float = 0.0) -> bool:
    """Write a velocity command (m/s and rad/s)."""
    robot.set_velocity(linear_x, angular_z)
    return True


@juiz_container_process(container_type="turtlebot3_burger")
def stop(robot) -> bool:
    """Write zero velocity to both wheels."""
    robot.stop()
    return True


@juiz_container_process(container_type="turtlebot3_burger")
def read_encoders(robot) -> dict:
    """Return left_rad and right_rad relative to the startup positions."""
    return robot.read_encoders()
