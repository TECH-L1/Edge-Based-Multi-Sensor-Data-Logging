"""scout_node.py — Scout Mini CAN Protocol V2 ROS2 Node for Jetson Orin.

ugv_sdk (agilexrobotics/ugv_sdk) 프로토콜 기반 정확한 CAN ID 구현.

하드웨어: candleLight USB-to-CAN 어댑터 (1d50:606f)
드라이버: gs_usb Python 라이브러리 (Jetson 커널에 gs_usb 모듈 없음)

발행 토픽:
  /scout/velocity   geometry_msgs/Twist  (linear.x m/s, angular.z rad/s)
  /scout/status     std_msgs/String      (JSON)

구독 토픽:
  /cmd_vel          geometry_msgs/Twist  (linear.x m/s, angular.z rad/s)

CSV 로그:
  scout_velocity_*.csv  — 선속도·각속도·횡속도·조향각
  scout_status_*.csv    — 배터리·상태·제어모드·오류코드
  scout_motor_*.csv     — 모터 RPM·전류·전압·온도
  scout_rc_*.csv        — RC 조이스틱 채널값 (ch1~ch4 %)
  scout_raw_*.csv       — 미인식 CAN 프레임 raw 기록

CAN ID (agilex_protocol_v2.h):
  0x211  System State, 0x221  Motion State
  0x231  Light State,  0x241  RC State
  0x251~0x254  Actuator HS (rpm, current, pulse)
  0x261~0x264  Actuator LS (voltage, temp, state)
  0x291  Motion Mode,  0x311  Odometry,  0x361  BMS Basic
"""
from __future__ import annotations

import csv
import json
import struct
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

from gs_usb.gs_usb import GsUsb
from gs_usb.gs_usb_frame import GsUsbFrame
from gs_usb.constants import GS_CAN_MODE_NORMAL

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

# ── CAN ID 정의 ───────────────────────────────────────────────────────────────
_ID_SYSTEM_STATE = 0x211
_ID_MOTION_STATE = 0x221
_ID_LIGHT_STATE  = 0x231
_ID_RC_STATE     = 0x241

_ID_ACT1_HS = 0x251
_ID_ACT2_HS = 0x252
_ID_ACT3_HS = 0x253
_ID_ACT4_HS = 0x254

_ID_ACT1_LS = 0x261
_ID_ACT2_LS = 0x262
_ID_ACT3_LS = 0x263
_ID_ACT4_LS = 0x264

_ID_MOTION_MODE = 0x291
_ID_ODOMETRY    = 0x311
_ID_BMS_BASIC   = 0x361

_HS_IDS = {_ID_ACT1_HS, _ID_ACT2_HS, _ID_ACT3_HS, _ID_ACT4_HS}
_LS_IDS = {_ID_ACT1_LS, _ID_ACT2_LS, _ID_ACT3_LS, _ID_ACT4_LS}

_MOTOR_LABEL  = {0: "ACT1", 1: "ACT2", 2: "ACT3", 3: "ACT4"}
_VEHICLE_STATE = {0x00: "NORMAL", 0x01: "ESTOP", 0x02: "ESTOP_RELEASED"}
_CONTROL_MODE  = {0x00: "STANDBY", 0x01: "CAN", 0x02: "SERIAL", 0x03: "RC"}

# ── 송신 CAN ID ───────────────────────────────────────────────────────────────
_ID_MOTION_CMD      = 0x111   # Scout Mini V2 모션 제어 명령
_ID_CTRL_MODE_CFG   = 0x421   # CAN_MSG_CTRL_MODE_CONFIG_ID (ugv_sdk)


def _build_motion_frame(
    linear_mps: float,
    angular_radps: float,
    count: int = 0,
) -> GsUsbFrame:
    """Protocol V2 모션 명령 프레임 (CAN ID 0x111, DLC 8, big-endian).

    bytes[0:2] linear_vel  int16 (*1000, 단위 0.001 m/s)  범위 ±1500
    bytes[2:4] angular_vel int16 (*1000, 단위 0.001 rad/s) 범위 ±1500
    bytes[4:6] lateral_vel int16 = 0 (차동 구동)
    bytes[6]   reserved 0x00
    bytes[7]   rolling counter 0-255
    """
    lv = int(max(-1500, min(1500, linear_mps   * 1000)))
    av = int(max(-1500, min(1500, angular_radps * 1000)))
    payload = struct.pack(">hhhBB", lv, av, 0, 0x00, count & 0xFF)
    return GsUsbFrame(can_id=_ID_MOTION_CMD, data=list(payload))


# ── CSV 헤더 ──────────────────────────────────────────────────────────────────
VELOCITY_HEADER = [
    "timestamp", "linear_vel_mps", "angular_vel_radps",
    "lateral_vel_mps", "steering_angle_rad",
]
STATUS_HEADER = [
    "timestamp", "vehicle_state", "control_mode",
    "battery_voltage_v", "error_code",
]
MOTOR_HEADER = [
    "timestamp", "motor_id",
    "rpm", "current_a", "pulse_count",
    "driver_voltage_v", "driver_temp_c", "motor_temp_c", "driver_state",
]
RC_HEADER = ["timestamp", "ch1_pct", "ch2_pct", "ch3_pct", "ch4_pct"]
RAW_HEADER = ["timestamp", "can_id_hex", "dlc", "data_hex"]


# ── 파싱 함수 (big-endian) ─────────────────────────────────────────────────────

def _i16(d: bytes, o: int) -> int:
    return struct.unpack_from(">h", d, o)[0]

def _u16(d: bytes, o: int) -> int:
    return struct.unpack_from(">H", d, o)[0]

def _i32(d: bytes, o: int) -> int:
    return struct.unpack_from(">i", d, o)[0]


def _parse_system_state(d: bytes) -> dict:
    return {
        "vehicle_state":     _VEHICLE_STATE.get(d[0], f"0x{d[0]:02X}"),
        "control_mode":      _CONTROL_MODE.get(d[1],  f"0x{d[1]:02X}"),
        "battery_voltage_v": _u16(d, 2) * 0.1,
        "error_code":        _u16(d, 4),
    }

def _parse_motion_state(d: bytes) -> dict:
    return {
        "linear_vel_mps":     _i16(d, 0) / 1000.0,
        "angular_vel_radps":  _i16(d, 2) / 1000.0,
        "lateral_vel_mps":    _i16(d, 4) / 1000.0,
        "steering_angle_rad": _i16(d, 6) / 1000.0,
    }

def _parse_actuator_hs(d: bytes, mid: int) -> dict:
    return {
        "motor_id":    mid,
        "rpm":         _i16(d, 0),
        "current_a":   _i16(d, 2) * 0.1,
        "pulse_count": _i32(d, 4),
    }

def _parse_actuator_ls(d: bytes, mid: int) -> dict:
    return {
        "motor_id":         mid,
        "driver_voltage_v": _u16(d, 0) * 0.1,
        "driver_temp_c":    _i16(d, 2),
        "motor_temp_c":     struct.unpack_from("b", d, 4)[0],
        "driver_state":     d[5],
    }

def _parse_bms_basic(d: bytes) -> dict:
    return {
        "battery_soc_pct": d[0],
        "battery_soh_pct": d[1],
        "voltage_v":       _u16(d, 2) * 0.1,
        "current_a":       _i16(d, 4) * 0.1,
        "temperature_c":   _i16(d, 6) * 0.1,
    }

def _parse_odometry(d: bytes) -> dict:
    return {
        "left_wheel_cnt":  _i32(d, 0),
        "right_wheel_cnt": _i32(d, 4),
    }

def _parse_rc_state(d: bytes) -> dict:
    return {
        "ch1_pct": _i16(d, 0) / 10.0,   # 좌 조이스틱 X
        "ch2_pct": _i16(d, 2) / 10.0,   # 좌 조이스틱 Y
        "ch3_pct": _i16(d, 4) / 10.0,   # 우 조이스틱 X
        "ch4_pct": _i16(d, 6) / 10.0,   # 우 조이스틱 Y
    }


# ── ROS2 Node ─────────────────────────────────────────────────────────────────

class ScoutNode(Node):
    def __init__(self) -> None:
        super().__init__("scout_node")

        self.declare_parameter("session_dir",  "")
        self.declare_parameter("can_channel",  "can0")
        self.declare_parameter("can_bitrate",  500000)

        self._vel_pub    = self.create_publisher(Twist,  "/scout/velocity", 10)
        self._status_pub = self.create_publisher(String, "/scout/status",   10)
        self._stop       = False

        session_dir   = self.get_parameter("session_dir").get_parameter_value().string_value
        self._bitrate = self.get_parameter("can_bitrate").get_parameter_value().integer_value

        self._session_dir = Path(session_dir) if session_dir else Path(".")
        self._session_dir.mkdir(parents=True, exist_ok=True)
        self._ts = datetime.now().strftime("%Y%m%d_%H%M%S")

        # 상태 캐시
        self._sys_cache: dict    = {}
        self._motion_cache: dict = {}
        self._motors_hs: dict    = {}
        self._motors_ls: dict    = {}
        self._bms_cache: dict    = {}
        self._odo_cache: dict    = {}
        self._lock = threading.Lock()

        # CAN ID 수신 통계
        self._frame_counts: dict[int, int] = {}
        self._stats_lock = threading.Lock()
        self._stats_start = time.monotonic()
        self.create_timer(10.0, self._log_frame_stats)

        # ── 송신 상태 ─────────────────────────────────────────────────────────
        self._dev: Optional[GsUsb] = None    # _run()에서 설정, 타이머에서 참조
        self._dev_lock = threading.Lock()

        self._cmd_linear:    float = 0.0
        self._cmd_angular:   float = 0.0
        self._cmd_lock = threading.Lock()
        self._last_cmd_time: float = 0.0     # 0.0 → watchdog 즉시 발동 (안전)
        self._cmd_count:     int   = 0

        self._cmd_sub    = self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)
        self._send_timer = self.create_timer(0.05, self._send_motion_cmd)  # 20Hz

        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ── 수신 루프 ─────────────────────────────────────────────────────────────

    def _run(self) -> None:
        vel_path    = self._session_dir / f"scout_velocity_{self._ts}.csv"
        status_path = self._session_dir / f"scout_status_{self._ts}.csv"
        motor_path  = self._session_dir / f"scout_motor_{self._ts}.csv"
        rc_path     = self._session_dir / f"scout_rc_{self._ts}.csv"
        raw_path    = self._session_dir / f"scout_raw_{self._ts}.csv"

        # gs_usb 장치 탐색
        devs = GsUsb.scan()
        if not devs:
            self.get_logger().error("candleLight USB-CAN 장치를 찾을 수 없습니다")
            return

        dev = devs[0]
        try:
            dev.set_bitrate(self._bitrate)
            dev.start(GS_CAN_MODE_NORMAL)
        except Exception as exc:
            self.get_logger().error(f"CAN 시작 실패: {exc}")
            return

        self.get_logger().info(
            f"candleLight CAN opened: {self._bitrate}bps  serial={dev.serial_number}"
        )

        with self._dev_lock:
            self._dev = dev

        # STANDBY → CAN 제어 모드 활성화 (ugv_sdk EnableCommandedMode)
        try:
            enable_frame = GsUsbFrame(
                can_id=_ID_CTRL_MODE_CFG,
                data=[0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
            )
            dev.send(enable_frame)
            self.get_logger().info("CAN control mode enable 전송 (0x421, mode=0x01)")
        except Exception as exc:
            self.get_logger().warn(f"CAN enable 전송 실패: {exc}")

        _motor_buf: dict = {}
        _motor_flush_cnt = 0
        _raw_flush_cnt   = 0

        try:
            with (
                vel_path.open("w",    newline="", encoding="utf-8") as fv,
                status_path.open("w", newline="", encoding="utf-8") as fs,
                motor_path.open("w",  newline="", encoding="utf-8") as fm,
                rc_path.open("w",     newline="", encoding="utf-8") as fr,
                raw_path.open("w",    newline="", encoding="utf-8") as fw,
            ):
                vel_w    = csv.writer(fv); vel_w.writerow(VELOCITY_HEADER);  fv.flush()
                status_w = csv.writer(fs); status_w.writerow(STATUS_HEADER); fs.flush()
                motor_w  = csv.writer(fm); motor_w.writerow(MOTOR_HEADER);   fm.flush()
                rc_w     = csv.writer(fr); rc_w.writerow(RC_HEADER);         fr.flush()
                raw_w    = csv.writer(fw); raw_w.writerow(RAW_HEADER);       fw.flush()

                while not self._stop:
                    frame = GsUsbFrame()
                    if not dev.read(frame, 100):   # 100ms timeout
                        continue

                    arb  = frame.can_id & 0x1FFFFFFF
                    data = bytes(frame.data[:frame.can_dlc])
                    if len(data) == 0:
                        continue

                    ts_ns = time.time_ns()
                    pc_ts = datetime.fromtimestamp(ts_ns / 1e9).isoformat()

                    # 수신 통계 카운팅
                    with self._stats_lock:
                        self._frame_counts[arb] = self._frame_counts.get(arb, 0) + 1

                    # ── Motion State 0x221 ────────────────────────────
                    if arb == _ID_MOTION_STATE and len(data) >= 8:
                        m = _parse_motion_state(data)
                        vel_w.writerow([
                            pc_ts,
                            m["linear_vel_mps"],
                            m["angular_vel_radps"],
                            m["lateral_vel_mps"],
                            m["steering_angle_rad"],
                        ])
                        fv.flush()
                        twist = Twist()
                        twist.linear.x  = m["linear_vel_mps"]
                        twist.angular.z = m["angular_vel_radps"]
                        self._vel_pub.publish(twist)
                        with self._lock:
                            self._motion_cache = m

                    # ── System State 0x211 ────────────────────────────
                    elif arb == _ID_SYSTEM_STATE and len(data) >= 6:
                        s = _parse_system_state(data)
                        status_w.writerow([
                            pc_ts,
                            s["vehicle_state"],
                            s["control_mode"],
                            s["battery_voltage_v"],
                            s["error_code"],
                        ])
                        fs.flush()
                        with self._lock:
                            self._sys_cache = s
                        self._publish_status(pc_ts)

                    # ── RC State 0x241 ────────────────────────────────
                    elif arb == _ID_RC_STATE and len(data) >= 8:
                        rc = _parse_rc_state(data)
                        rc_w.writerow([
                            pc_ts,
                            rc["ch1_pct"],
                            rc["ch2_pct"],
                            rc["ch3_pct"],
                            rc["ch4_pct"],
                        ])
                        fr.flush()

                    # ── Actuator HS 0x251-0x254 ───────────────────────
                    elif arb in _HS_IDS and len(data) >= 8:
                        mid = arb - _ID_ACT1_HS
                        hs  = _parse_actuator_hs(data, mid)
                        with self._lock:
                            self._motors_hs[mid] = hs
                        _motor_buf.setdefault(mid, {})["hs"] = hs
                        _motor_buf[mid]["ts"] = pc_ts
                        self._write_motor_row(motor_w, mid, pc_ts, _motor_buf)
                        _motor_flush_cnt += 1
                        if _motor_flush_cnt >= 30:
                            fm.flush()
                            _motor_flush_cnt = 0

                    # ── Actuator LS 0x261-0x264 ───────────────────────
                    elif arb in _LS_IDS and len(data) >= 6:
                        mid = arb - _ID_ACT1_LS
                        ls  = _parse_actuator_ls(data, mid)
                        with self._lock:
                            self._motors_ls[mid] = ls
                        _motor_buf.setdefault(mid, {})["ls"] = ls
                        _motor_buf[mid]["ts"] = pc_ts
                        self._write_motor_row(motor_w, mid, pc_ts, _motor_buf)

                    # ── BMS 0x361 ─────────────────────────────────────
                    elif arb == _ID_BMS_BASIC and len(data) >= 8:
                        with self._lock:
                            self._bms_cache = _parse_bms_basic(data)

                    # ── Odometry 0x311 ────────────────────────────────
                    elif arb == _ID_ODOMETRY and len(data) >= 8:
                        with self._lock:
                            self._odo_cache = _parse_odometry(data)

                    # ── 미인식 프레임 raw 로깅 ─────────────────────────
                    else:
                        raw_w.writerow([
                            pc_ts,
                            f"0x{arb:03X}",
                            frame.can_dlc,
                            data.hex(),
                        ])
                        _raw_flush_cnt += 1
                        if _raw_flush_cnt >= 100:
                            fw.flush()
                            _raw_flush_cnt = 0

        except Exception as exc:
            self.get_logger().error(f"CAN 수신 오류: {exc}")
        finally:
            with self._dev_lock:
                self._dev = None    # 타이머가 종료 중 장치에 접근하지 못하도록
            try:
                dev.stop()
                self.get_logger().info("CAN 버스 닫힘")
            except Exception:
                pass

    # ── 송신 콜백 ─────────────────────────────────────────────────────────────

    def _cmd_vel_cb(self, msg: Twist) -> None:
        with self._cmd_lock:
            self._cmd_linear    = float(msg.linear.x)
            self._cmd_angular   = float(msg.angular.z)
            self._last_cmd_time = time.monotonic()

    def _send_motion_cmd(self) -> None:
        with self._dev_lock:
            dev = self._dev
        if dev is None:
            return

        with self._cmd_lock:
            elapsed = time.monotonic() - self._last_cmd_time
            lin = 0.0 if elapsed > 0.5 else self._cmd_linear
            ang = 0.0 if elapsed > 0.5 else self._cmd_angular
            self._cmd_count = (self._cmd_count + 1) & 0xFF
            count = self._cmd_count

        frame = _build_motion_frame(lin, ang, count)
        try:
            with self._dev_lock:
                if self._dev is not None:
                    self._dev.send(frame)
                    if count % 100 == 0:
                        self.get_logger().info(
                            f"CAN TX 0x{_ID_MOTION_CMD:03X}: "
                            f"lin={lin:.3f} ang={ang:.3f} count={count}"
                        )
        except Exception as exc:
            self.get_logger().warn(f"CAN 송신 오류: {exc}")

    def _log_frame_stats(self) -> None:
        with self._stats_lock:
            counts = dict(self._frame_counts)
            elapsed = time.monotonic() - self._stats_start
            self._frame_counts.clear()
            self._stats_start = time.monotonic()

        if not counts:
            self.get_logger().info(f"CAN stats [{elapsed:.1f}s]  total=0 (프레임 없음)")
            return

        total = sum(counts.values())
        lines = [f"CAN stats [{elapsed:.1f}s]  total={total}"]
        for can_id in sorted(counts):
            lines.append(f"  0x{can_id:03X}: {counts[can_id]} frames")
        self.get_logger().info("\n".join(lines))

    @staticmethod
    def _write_motor_row(writer, mid, ts, buf):
        entry = buf.get(mid, {})
        hs = entry.get("hs", {})
        ls = entry.get("ls", {})
        writer.writerow([
            ts,
            _MOTOR_LABEL.get(mid, f"ACT{mid+1}"),
            hs.get("rpm", ""),
            hs.get("current_a", ""),
            hs.get("pulse_count", ""),
            ls.get("driver_voltage_v", ""),
            ls.get("driver_temp_c", ""),
            ls.get("motor_temp_c", ""),
            ls.get("driver_state", ""),
        ])

    def _publish_status(self, timestamp: str) -> None:
        with self._lock:
            payload = {
                "timestamp": timestamp,
                **self._sys_cache,
                "motion":   dict(self._motion_cache),
                "motors_hs": {str(k): v for k, v in self._motors_hs.items()},
                "motors_ls": {str(k): v for k, v in self._motors_ls.items()},
                "bms":      dict(self._bms_cache),
                "odometry": dict(self._odo_cache),
            }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def destroy_node(self) -> None:
        self._stop = True
        self._thread.join(timeout=5.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = ScoutNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
