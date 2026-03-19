"""imu_node.py — VectorNav VN-100T IMU ROS2 Node for Jetson Orin.

Publishes sensor_msgs/Imu to /imu/data at up to 400 Hz.
Writes basic_log_*.csv and optional_log_*.csv to session_dir.

ros2 run multi_sensor_logging imu_node \\
    --ros-args -p session_dir:=/path/to/session -p hz:=400.0
"""
from __future__ import annotations

import csv
import glob
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

from serial.tools import list_ports
from vectornav import Registers, Sensor, VnException

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu as RosImu

_SENSOR_BASE_RATE_HZ = 800  # VN-100 internal IMU rate

BASIC_HEADER = [
    "timestamp",
    "yaw", "pitch", "roll",
    "q_w", "q_x", "q_y", "q_z",
    "ax", "ay", "az",
    "gx", "gy", "gz",
    "mx", "my", "mz",
]

OPTIONAL_HEADER = [
    "timestamp",
    "lin_ax", "lin_ay", "lin_az",
    "temperature",
    "pressure",
    "dtheta_x", "dtheta_y", "dtheta_z", "dtheta_time",
    "dvel_x", "dvel_y", "dvel_z",
]


def _autodetect_port() -> str:
    for port in list_ports.comports():
        if port.device.startswith("/dev/ttyUSB"):
            return port.device
    usb_ports = sorted(glob.glob("/dev/ttyUSB*"))
    if usb_ports:
        return usb_ports[0]
    raise FileNotFoundError("No serial port found matching /dev/ttyUSB*")


class ImuNode(Node):
    def __init__(self) -> None:
        super().__init__("imu_node")

        self.declare_parameter("session_dir", "")
        self.declare_parameter("hz", 400.0)
        self.declare_parameter("port", "auto")

        self._pub = self.create_publisher(RosImu, "/imu/data", 10)
        self._stop = False
        self._sensor: Optional[Sensor] = None

        session_dir = self.get_parameter("session_dir").get_parameter_value().string_value
        self._hz    = self.get_parameter("hz").get_parameter_value().double_value
        port_param  = self.get_parameter("port").get_parameter_value().string_value

        if port_param == "auto":
            try:
                self._port = _autodetect_port()
            except FileNotFoundError as exc:
                self.get_logger().error(str(exc))
                raise
        else:
            self._port = port_param

        self._session_dir = Path(session_dir) if session_dir else Path(".")
        self._session_dir.mkdir(parents=True, exist_ok=True)
        self._ts = datetime.now().strftime("%Y%m%d_%H%M%S")

        self.get_logger().info(f"IMU port       : {self._port}")
        self.get_logger().info(f"IMU rate       : {self._hz} Hz")
        self.get_logger().info(f"Session dir    : {self._session_dir.resolve()}")

        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------

    def _run(self) -> None:
        basic_path    = self._session_dir / f"basic_log_{self._ts}.csv"
        optional_path = self._session_dir / f"optional_log_{self._ts}.csv"

        try:
            self._sensor = Sensor()
            self._sensor.autoConnect(self._port)
            self.get_logger().info(
                f"Connected to {self._port} @ {self._sensor.connectedBaudRate()} baud"
            )

            # Configure binary output
            rate_divisor = max(1, round(_SENSOR_BASE_RATE_HZ / self._hz))
            bin_out = Registers.System.BinaryOutput1()
            bin_out.asyncMode.serial1 = 1
            bin_out.rateDivisor = rate_divisor
            bin_out.common.ypr         = 1
            bin_out.imu.accel          = 1
            bin_out.imu.angularRate    = 1
            bin_out.imu.mag            = 1
            bin_out.attitude.quaternion  = 1
            bin_out.attitude.linBodyAcc  = 1
            bin_out.imu.temperature    = 1
            bin_out.imu.pressure       = 1
            bin_out.imu.deltaTheta     = 1
            bin_out.imu.deltaVel       = 1
            self._sensor.writeRegister(bin_out)
            self._sensor.getMostRecentMeasurement()  # flush stale data

            with (
                basic_path.open("w", newline="", encoding="utf-8") as bf,
                optional_path.open("w", newline="", encoding="utf-8") as of,
            ):
                basic_w    = csv.writer(bf)
                optional_w = csv.writer(of)
                basic_w.writerow(BASIC_HEADER)
                optional_w.writerow(OPTIONAL_HEADER)
                bf.flush()
                of.flush()

                while not self._stop:
                    composite = self._sensor.getNextMeasurement()
                    if composite is None or not composite.matchesMessage(bin_out):
                        continue

                    try:
                        self._sensor.throwIfAsyncError()
                    except VnException as exc:
                        self.get_logger().warn(f"Async sensor error: {exc}")
                        continue

                    ypr   = composite.attitude.ypr
                    accel = composite.imu.accel
                    gyro  = composite.imu.angularRate
                    mag   = composite.imu.mag

                    if ypr is None or accel is None or gyro is None or mag is None:
                        continue

                    quat   = composite.attitude.quaternion
                    lin    = composite.attitude.linBodyAcc
                    temp   = composite.imu.temperature
                    pres   = composite.imu.pressure
                    dtheta = composite.imu.deltaTheta
                    dvel   = composite.imu.deltaVel

                    ts_ns     = time.time_ns()
                    timestamp = datetime.fromtimestamp(ts_ns / 1e9).isoformat()

                    basic_w.writerow([
                        timestamp,
                        ypr.yaw, ypr.pitch, ypr.roll,
                        quat.scalar if quat else "",
                        quat.vector[0] if quat else "",
                        quat.vector[1] if quat else "",
                        quat.vector[2] if quat else "",
                        accel[0], accel[1], accel[2],
                        gyro[0],  gyro[1],  gyro[2],
                        mag[0],   mag[1],   mag[2],
                    ])
                    bf.flush()

                    optional_w.writerow([
                        timestamp,
                        lin[0] if lin is not None else "",
                        lin[1] if lin is not None else "",
                        lin[2] if lin is not None else "",
                        temp   if temp  is not None else "",
                        pres   if pres  is not None else "",
                        dtheta.deltaTheta[0] if dtheta else "",
                        dtheta.deltaTheta[1] if dtheta else "",
                        dtheta.deltaTheta[2] if dtheta else "",
                        dtheta.deltaTime     if dtheta else "",
                        dvel[0] if dvel is not None else "",
                        dvel[1] if dvel is not None else "",
                        dvel[2] if dvel is not None else "",
                    ])
                    of.flush()

                    # Publish ROS2 message
                    if quat is not None:
                        ros_msg = RosImu()
                        ros_msg.header.frame_id = "imu"
                        ros_msg.header.stamp    = self.get_clock().now().to_msg()
                        ros_msg.orientation.w   = float(quat.scalar)
                        ros_msg.orientation.x   = float(quat.vector[0])
                        ros_msg.orientation.y   = float(quat.vector[1])
                        ros_msg.orientation.z   = float(quat.vector[2])
                        ros_msg.angular_velocity.x    = float(gyro[0])
                        ros_msg.angular_velocity.y    = float(gyro[1])
                        ros_msg.angular_velocity.z    = float(gyro[2])
                        ros_msg.linear_acceleration.x = float(accel[0])
                        ros_msg.linear_acceleration.y = float(accel[1])
                        ros_msg.linear_acceleration.z = float(accel[2])
                        self._pub.publish(ros_msg)

                    # Display YPR + GPS status from shared file
                    try:
                        gps_status = Path("/tmp/gps_fix_status").read_text().strip()
                    except OSError:
                        gps_status = "GPS: --"
                    print(
                        f"YPR: {ypr.yaw:9.3f} {ypr.pitch:9.3f} {ypr.roll:9.3f}"
                        f"   |   {gps_status}",
                        end="\r", flush=True,
                    )

        except VnException as exc:
            self.get_logger().error(f"VectorNav error: {exc}")
        except OSError as exc:
            self.get_logger().error(f"OS/serial error: {exc}")
        finally:
            if self._sensor is not None:
                try:
                    self._sensor.disconnect()
                    self.get_logger().info("Sensor disconnected.")
                except Exception as exc:
                    self.get_logger().warn(f"Disconnect error: {exc}")

    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        self._stop = True
        if self._sensor is not None:
            try:
                self._sensor.disconnect()
            except Exception:
                pass
        self._thread.join(timeout=3.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
