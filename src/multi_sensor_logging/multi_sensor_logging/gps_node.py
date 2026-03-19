"""gps_node.py — u-blox EVK-M91 GPS ROS2 Node for Jetson Orin (SPG 4.04).

Publishes sensor_msgs/NavSatFix to /gps/fix at 10 Hz.
Writes 4 CSV files: gps_log, gps_rxm_measx, gps_nav_sig, gps_nav_cov.

ros2 run multi_sensor_logging gps_node \\
    --ros-args -p session_dir:=/path/to/session
"""
from __future__ import annotations

import csv
import glob
import threading
import time
from datetime import datetime
from pathlib import Path

import serial
from pyubx2 import UBXMessage, UBXReader, SET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

_FIX_STYLE = {
    0: ("\033[91m", "NO FIX  "),
    1: ("\033[93m", "DR ONLY "),
    2: ("\033[93m", "2D FIX  "),
    3: ("\033[92m", "3D FIX\u2713"),
    4: ("\033[96m", "GNSS+DR\u2713"),
}

GPS_HEADER = [
    "timestamp", "gps_datetime", "fix_type", "num_sats",
    "lat", "lon", "alt", "alt_msl",
    "speed", "heading",
    "h_acc", "v_acc", "s_acc", "head_acc", "p_dop",
]

MEASX_HEADER = [
    "timestamp", "gpsTOW",
    "gnssId", "svId", "cNo", "mpathIndic",
    "dopplerMS", "dopplerHz",
    "wholeChips", "fracChips", "codePhase", "intCodePhase", "pseuRangeRMSErr",
]

SIG_HEADER = [
    "timestamp", "iTOW",
    "gnssId", "svId", "sigId", "freqId",
    "cno", "qualityInd", "corrSource", "ionoModel",
    "prRes", "prUsed", "doUsed", "crUsed", "health",
]

COV_HEADER = [
    "timestamp", "iTOW",
    "posCovNN", "posCovNE", "posCovND",
    "posCovEE", "posCovED", "posCovDD",
    "velCovNN", "velCovNE", "velCovND",
    "velCovEE", "velCovED", "velCovDD",
    "posCovValid", "velCovValid",
]


def _autodetect_port() -> str:
    acm_ports = sorted(glob.glob("/dev/ttyACM*"))
    if acm_ports:
        return acm_ports[0]
    usb_ports = sorted(glob.glob("/dev/ttyUSB*"))
    if usb_ports:
        return usb_ports[0]
    raise FileNotFoundError("No serial port found matching /dev/ttyACM* or /dev/ttyUSB*")


def _set_nav_rate(ser: serial.Serial, rate_hz: int = 10) -> None:
    meas_rate_ms = 1000 // rate_hz
    msg = UBXMessage(
        "CFG", "CFG-RATE", SET,
        measRate=meas_rate_ms, navRate=1, timeRef=1,
    )
    ser.write(msg.serialize())
    time.sleep(0.1)


def _enable_messages(ser: serial.Serial) -> None:
    configs = [
        (0x01, 0x07, "NAV-PVT"),
        (0x02, 0x14, "RXM-MEASX"),
        (0x01, 0x43, "NAV-SIG"),
        (0x01, 0x36, "NAV-COV"),
    ]
    for msg_class, msg_id, name in configs:
        msg = UBXMessage(
            "CFG", "CFG-MSG", SET,
            msgClass=msg_class, msgID=msg_id,
            rateDDC=0, rateUART1=1, rateUART2=0, rateUSB=1, rateSPI=0, reserved=0,
        )
        ser.write(msg.serialize())
        time.sleep(0.1)
        print(f"[GPS] Enabled {name}")


class GpsNode(Node):
    def __init__(self) -> None:
        super().__init__("gps_node")

        self.declare_parameter("session_dir", "")
        self.declare_parameter("port", "auto")
        self.declare_parameter("baud", 921600)

        self._pub = self.create_publisher(NavSatFix, "/gps/fix", 10)
        self._stop = False

        session_dir = self.get_parameter("session_dir").get_parameter_value().string_value
        self._baud  = self.get_parameter("baud").get_parameter_value().integer_value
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

        self.get_logger().info(f"GPS port       : {self._port} @ {self._baud} baud")
        self.get_logger().info(f"Session dir    : {self._session_dir.resolve()}")

        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------

    def _run(self) -> None:
        gps_path   = self._session_dir / f"gps_log_{self._ts}.csv"
        measx_path = self._session_dir / f"gps_rxm_measx_{self._ts}.csv"
        sig_path   = self._session_dir / f"gps_nav_sig_{self._ts}.csv"
        cov_path   = self._session_dir / f"gps_nav_cov_{self._ts}.csv"

        try:
            with (
                serial.Serial(self._port, self._baud, timeout=1) as ser,
                gps_path.open("w",   newline="", encoding="utf-8") as fg,
                measx_path.open("w", newline="", encoding="utf-8") as fm,
                sig_path.open("w",   newline="", encoding="utf-8") as fs,
                cov_path.open("w",   newline="", encoding="utf-8") as fc,
            ):
                gps_w   = csv.writer(fg);  gps_w.writerow(GPS_HEADER);     fg.flush()
                measx_w = csv.writer(fm);  measx_w.writerow(MEASX_HEADER); fm.flush()
                sig_w   = csv.writer(fs);  sig_w.writerow(SIG_HEADER);     fs.flush()
                cov_w   = csv.writer(fc);  cov_w.writerow(COV_HEADER);     fc.flush()

                _set_nav_rate(ser, rate_hz=10)
                _enable_messages(ser)

                ubr = UBXReader(ser, protfilter=2)
                _measx_epoch = 0
                _sig_epoch   = 0

                while not self._stop:
                    _, msg = ubr.read()
                    if msg is None:
                        continue

                    # ── NAV-PVT ──────────────────────────────────────
                    if msg.identity == "NAV-PVT":
                        ts_ns  = time.time_ns()
                        pc_ts  = datetime.fromtimestamp(ts_ns / 1e9).isoformat()
                        gps_dt = (
                            f"{msg.year:04d}-{msg.month:02d}-{msg.day:02d} "
                            f"{msg.hour:02d}:{msg.min:02d}:{msg.second:02d}"
                        )
                        gps_w.writerow([
                            pc_ts, gps_dt,
                            msg.fixType, msg.numSV,
                            msg.lat, msg.lon,
                            msg.height * 1e-3, msg.hMSL * 1e-3,
                            msg.gSpeed * 1e-3, msg.headMot * 1e-5,
                            msg.hAcc * 1e-3, msg.vAcc * 1e-3,
                            msg.sAcc * 1e-3, msg.headAcc * 1e-5,
                            msg.pDOP * 0.01,
                        ])
                        fg.flush()

                        # Publish NavSatFix
                        ros_msg = NavSatFix()
                        ros_msg.header.frame_id = "gps"
                        ros_msg.header.stamp    = self.get_clock().now().to_msg()
                        ros_msg.status.status   = (
                            NavSatStatus.STATUS_FIX if msg.fixType >= 2
                            else NavSatStatus.STATUS_NO_FIX
                        )
                        ros_msg.status.service  = NavSatStatus.SERVICE_GPS
                        ros_msg.latitude        = float(msg.lat)
                        ros_msg.longitude       = float(msg.lon)
                        ros_msg.altitude        = float(msg.hMSL * 1e-3)
                        h_acc = float(msg.hAcc * 1e-3)
                        v_acc = float(msg.vAcc * 1e-3)
                        ros_msg.position_covariance = [
                            h_acc**2, 0.0, 0.0,
                            0.0, h_acc**2, 0.0,
                            0.0, 0.0, v_acc**2,
                        ]
                        ros_msg.position_covariance_type = (
                            NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
                        )
                        self._pub.publish(ros_msg)

                        # Update shared GPS status file (read by imu_node)
                        color, label = _FIX_STYLE.get(
                            msg.fixType if isinstance(msg.fixType, int) else -1,
                            ("\033[37m", f"{msg.fixType!s:<8}"),
                        )
                        try:
                            Path("/tmp/gps_fix_status").write_text(
                                f"GPS {label.strip()}  SATS:{msg.numSV:2d}"
                            )
                        except OSError:
                            pass

                    # ── RXM-MEASX ────────────────────────────────────
                    elif msg.identity == "RXM-MEASX":
                        ts_ns = time.time_ns()
                        pc_ts = datetime.fromtimestamp(ts_ns / 1e9).isoformat()
                        for i in range(1, msg.numSv + 1):
                            idx = f"_{i:02d}"
                            measx_w.writerow([
                                pc_ts,
                                msg.gpsTOW,
                                getattr(msg, f"gnssId{idx}"),
                                getattr(msg, f"svId{idx}"),
                                getattr(msg, f"cNo{idx}"),
                                getattr(msg, f"mpathIndic{idx}"),
                                getattr(msg, f"dopplerMS{idx}"),
                                getattr(msg, f"dopplerHz{idx}"),
                                getattr(msg, f"wholeChips{idx}"),
                                getattr(msg, f"fracChips{idx}"),
                                getattr(msg, f"codePhase{idx}"),
                                getattr(msg, f"intCodePhase{idx}"),
                                getattr(msg, f"pseuRangeRMSErr{idx}"),
                            ])
                        _measx_epoch += 1
                        if _measx_epoch >= 10:
                            fm.flush()
                            _measx_epoch = 0

                    # ── NAV-SIG ──────────────────────────────────────
                    elif msg.identity == "NAV-SIG":
                        ts_ns = time.time_ns()
                        pc_ts = datetime.fromtimestamp(ts_ns / 1e9).isoformat()
                        for i in range(1, msg.numSigs + 1):
                            idx = f"_{i:02d}"
                            sig_w.writerow([
                                pc_ts,
                                msg.iTOW,
                                getattr(msg, f"gnssId{idx}"),
                                getattr(msg, f"svId{idx}"),
                                getattr(msg, f"sigId{idx}"),
                                getattr(msg, f"freqId{idx}"),
                                getattr(msg, f"cno{idx}"),
                                getattr(msg, f"qualityInd{idx}"),
                                getattr(msg, f"corrSource{idx}"),
                                getattr(msg, f"ionoModel{idx}"),
                                getattr(msg, f"prRes{idx}"),
                                getattr(msg, f"prUsed{idx}"),
                                getattr(msg, f"doUsed{idx}"),
                                getattr(msg, f"crUsed{idx}"),
                                getattr(msg, f"health{idx}"),
                            ])
                        _sig_epoch += 1
                        if _sig_epoch >= 10:
                            fs.flush()
                            _sig_epoch = 0

                    # ── NAV-COV ──────────────────────────────────────
                    elif msg.identity == "NAV-COV":
                        ts_ns = time.time_ns()
                        pc_ts = datetime.fromtimestamp(ts_ns / 1e9).isoformat()
                        cov_w.writerow([
                            pc_ts, msg.iTOW,
                            msg.posCovNN, msg.posCovNE, msg.posCovND,
                            msg.posCovEE, msg.posCovED, msg.posCovDD,
                            msg.velCovNN, msg.velCovNE, msg.velCovND,
                            msg.velCovEE, msg.velCovED, msg.velCovDD,
                            msg.posCovValid, msg.velCovValid,
                        ])
                        fc.flush()

        except serial.SerialException as exc:
            self.get_logger().error(f"Serial error: {exc}")
        except OSError as exc:
            self.get_logger().error(f"OS error: {exc}")

    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        self._stop = True
        self._thread.join(timeout=3.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = GpsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
