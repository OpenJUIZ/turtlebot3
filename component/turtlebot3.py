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
LIDAR_PACKET_SIZE = 42
LIDAR_SCAN_MAX_AGE = 1.0  # s
LOGGER = logging.getLogger(__name__)


class LDS01:
    def __init__(self, serial_port):
        self._serial = serial_port
        self._stop = threading.Event()
        self._scan = None
        self._read_error = None
        self._reader = threading.Thread(target=self._read_scans, daemon=True)
        try:
            self._serial.timeout = 0.1
            self._serial.write_timeout = 0.1
            self._serial.write(b"b")
            self._reader.start()
        except BaseException:
            self._serial.close()
            raise

    def _read_scans(self) -> None:
        # The ROBOTIS LDS-01 protocol sends 60 packets of six samples per turn.
        # Synchronize on the header and publish only complete revolutions.
        pending = bytearray()
        scan = []
        try:
            while not self._stop.is_set():
                chunk = self._serial.read(LIDAR_PACKET_SIZE)
                if not chunk:
                    pending.clear()
                    scan.clear()
                    continue
                pending.extend(chunk)
                while len(pending) >= LIDAR_PACKET_SIZE:
                    segment = pending[1] - 0xA0
                    if pending[0] != 0xFA or not 0 <= segment < 60:
                        del pending[0]
                        scan.clear()
                        continue
                    packet = pending[:LIDAR_PACKET_SIZE]
                    del pending[:LIDAR_PACKET_SIZE]
                    if segment == 0:
                        scan = []
                    if segment * 6 != len(scan):
                        scan.clear()
                        continue
                    for offset in range(6, 40, 6):
                        distance_mm = int.from_bytes(packet[offset:offset + 2], "little")
                        scan.append(distance_mm / 1000 if 120 <= distance_mm <= 3500 else None)
                    if segment == 59:
                        self._scan = (time.monotonic(), tuple(reversed(scan)))
                        scan.clear()
        except Exception as error:
            self._read_error = error

    def read(self) -> dict:
        if self._read_error is not None:
            raise RuntimeError("LDS-01 serial read failed") from self._read_error
        scan = self._scan
        if scan is None or time.monotonic() - scan[0] > LIDAR_SCAN_MAX_AGE:
            return {"angle_min_deg": 0, "angle_increment_deg": 1, "ranges_m": None}
        return {"angle_min_deg": 0, "angle_increment_deg": 1, "ranges_m": list(scan[1])}

    def close(self) -> None:
        self._stop.set()
        self._reader.join()
        try:
            self._serial.write(b"e")
        finally:
            self._serial.close()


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
        self._lidar_lock = threading.Lock()
        self._lidar = None
        self._imu = None
        self._opencr_reads_valid = True
        self._robot = robot = init_robot()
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
            self._require_opencr_reads()
            try:
                return {name: sensor.getValue() for name, sensor in self._encoders.items()}
            except Exception:
                self._opencr_reads_valid = False
                raise

    def read_imu(self) -> dict:
        with self._condition:
            self._require_opencr_reads()
            if self._imu is None:
                acceleration = self._robot.getDevice("accelerometer")
                gyro = self._robot.getDevice("gyro")
                orientation = self._robot.getDevice("inertial unit")
                self._imu = (acceleration, gyro, orientation)
            acceleration, gyro, orientation = self._imu
            try:
                acceleration_raw = acceleration.getValues()
                angular_velocity = gyro.getValues()
                rpy_rad = [math.radians(value) for value in orientation.getRollPitchYaw()]
                for values in (acceleration_raw, angular_velocity, rpy_rad):
                    if len(values) != 3 or not all(math.isfinite(value) for value in values):
                        raise ValueError("Expected three finite values in OpenCR IMU response")
            except Exception:
                self._opencr_reads_valid = False
                raise
            return {
                "acceleration_raw": acceleration_raw,
                "angular_velocity_rad_s": angular_velocity,
                "rpy_rad": rpy_rad,
            }

    def read_lidar(self) -> dict:
        with self._lidar_lock:
            self._require_open()
            if self._lidar is None:
                # Reuse NoROS's LDS-01 port selection. Our reader also handles
                # packet resynchronization and publishes only complete scans.
                device = self._robot.getDevice("LDS-01")
                self._lidar = LDS01(device.serial)
            return self._lidar.read()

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
            with self._lidar_lock:
                if self._lidar is not None:
                    lidar = self._lidar
                    self._lidar = None
                    lidar.close()

    def _require_open(self) -> None:
        if self._closed:
            raise RuntimeError("TurtleBot3 is closed")

    def _require_opencr_reads(self) -> None:
        self._require_open()
        # OpenCR replies have no request ID. A late reply after a sensor
        # failure could be mistaken for the response to another sensor.
        if not self._opencr_reads_valid:
            raise RuntimeError("Restart TurtleBot3 after an OpenCR sensor read failure")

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


@juiz_container_process(container_type="turtlebot3_burger")
def read_imu(robot) -> dict:
    """Read acceleration counts, angular velocity and roll/pitch/yaw."""
    return robot.read_imu()


@juiz_container_process(container_type="turtlebot3_burger")
def read_lidar(robot) -> dict:
    """Read the latest complete LDS-01 scan in metres."""
    return robot.read_lidar()
