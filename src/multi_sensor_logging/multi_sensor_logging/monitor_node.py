"""monitor_node.py — 실시간 센서 상태 대시보드.

/imu/data, /gps/fix, /camera/image_raw, /scout/velocity, /scout/status 를
구독해 터미널에 ANSI 인플레이스 갱신 형태로 출력.

별도 터미널에서 실행:
    ros2 run multi_sensor_logging monitor_node
"""
from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from datetime import datetime

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2
from std_msgs.msg import String

# ── ANSI 컬러 ──────────────────────────────────────────────────────────────
_R  = "\033[91m"
_Y  = "\033[93m"
_G  = "\033[92m"
_C  = "\033[96m"
_W  = "\033[97m"
_DIM= "\033[90m"
_B  = "\033[1m"
_RST= "\033[0m"

_CLEAR_LINE = "\033[2K"
_HIDE_CURSOR= "\033[?25l"
_SHOW_CURSOR= "\033[?25h"

_NLINES = 27   # 대시보드 총 줄 수


def _hz_color(hz: float, target: float) -> str:
    if hz <= 0:           return _R
    if hz < target * 0.8: return _Y
    return _G


class RateCounter:
    def __init__(self, window: int = 60) -> None:
        self._ts: deque[float] = deque(maxlen=window)

    def tick(self) -> None:
        self._ts.append(time.monotonic())

    @property
    def hz(self) -> float:
        if len(self._ts) < 2:
            return 0.0
        span = self._ts[-1] - self._ts[0]
        return (len(self._ts) - 1) / span if span > 0 else 0.0


class MonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("monitor_node")

        self.create_subscription(Imu,          "/imu/data",          self._cb_imu,    10)
        self.create_subscription(NavSatFix,    "/gps/fix",           self._cb_gps,    10)
        self.create_subscription(Image,        "/camera/image_raw",  self._cb_cam,    10)
        self.create_subscription(Twist,        "/scout/velocity",    self._cb_vel,    10)
        self.create_subscription(String,       "/scout/status",      self._cb_status, 10)
        self.create_subscription(PointCloud2,  "/points",            self._cb_lidar,  10)

        self._imu: Imu | None            = None
        self._gps: NavSatFix | None      = None
        self._cam_w   = 0
        self._cam_h   = 0
        self._cam_enc = ""
        self._scout_vel: Twist | None    = None
        self._scout_status: dict         = {}
        self._lidar_pts  = 0
        self._lidar_fields: list[str]    = []

        self._imu_rate   = RateCounter(window=100)
        self._gps_rate   = RateCounter(window=20)
        self._cam_rate   = RateCounter(window=30)
        self._scout_rate = RateCounter(window=20)
        self._lidar_rate = RateCounter(window=20)

        self._lock  = threading.Lock()
        self._first = True
        print(_HIDE_CURSOR, end="", flush=True)

        self.create_timer(0.1, self._refresh)

    # ── 콜백 ────────────────────────────────────────────────────────────────

    def _cb_imu(self, msg: Imu) -> None:
        with self._lock:
            self._imu = msg
            self._imu_rate.tick()

    def _cb_gps(self, msg: NavSatFix) -> None:
        with self._lock:
            self._gps = msg
            self._gps_rate.tick()

    def _cb_cam(self, msg: Image) -> None:
        with self._lock:
            self._cam_w   = msg.width
            self._cam_h   = msg.height
            self._cam_enc = msg.encoding
            self._cam_rate.tick()

    def _cb_vel(self, msg: Twist) -> None:
        with self._lock:
            self._scout_vel = msg
            self._scout_rate.tick()

    def _cb_status(self, msg: String) -> None:
        with self._lock:
            try:
                self._scout_status = json.loads(msg.data)
            except Exception:
                pass

    def _cb_lidar(self, msg: PointCloud2) -> None:
        with self._lock:
            self._lidar_pts = msg.width * msg.height
            self._lidar_fields = [f.name for f in msg.fields]
            self._lidar_rate.tick()

    # ── 대시보드 렌더링 ───────────────────────────────────────────────────────

    def _refresh(self) -> None:
        with self._lock:
            imu          = self._imu
            gps          = self._gps
            imu_hz       = self._imu_rate.hz
            gps_hz       = self._gps_rate.hz
            cam_hz       = self._cam_rate.hz
            scout_hz     = self._scout_rate.hz
            lidar_hz     = self._lidar_rate.hz
            cam_w        = self._cam_w
            cam_h        = self._cam_h
            cam_enc      = self._cam_enc
            scout_vel    = self._scout_vel
            scout_stat   = dict(self._scout_status)
            lidar_pts    = self._lidar_pts
            lidar_fields = list(self._lidar_fields)

        lines = self._build(
            imu, gps, imu_hz, gps_hz, cam_hz, cam_w, cam_h, cam_enc,
            scout_vel, scout_hz, scout_stat,
            lidar_hz, lidar_pts, lidar_fields,
        )

        if not self._first:
            print(f"\033[{_NLINES}A", end="", flush=False)
        self._first = False
        print("\n".join(lines), flush=True)

    @staticmethod
    def _build(
        imu, gps, imu_hz, gps_hz, cam_hz,
        cam_w, cam_h, cam_enc,
        scout_vel, scout_hz, scout_stat,
        lidar_hz, lidar_pts, lidar_fields,
    ) -> list[str]:
        W   = 60
        now = datetime.now().strftime("%Y-%m-%d  %H:%M:%S.%f")[:-3]

        def bar(label, color):
            return f"{_B}{color}{label}{_RST}"

        def hz_str(hz, target):
            c = _hz_color(hz, target)
            return f"{c}{hz:6.1f} Hz{_RST}"

        lines: list[str] = []

        # ── 헤더 ─────────────────────────────────────────────────────────
        lines.append(f"{_B}{_C}{'═'*W}{_RST}")
        lines.append(f"{_B}{_C}  SENSOR MONITOR   {_DIM}{now}{_RST}")
        lines.append(f"{_B}{_C}{'─'*W}{_RST}")

        # ── IMU ──────────────────────────────────────────────────────────
        lines.append(f"  {bar('IMU', _W)}  /imu/data            {hz_str(imu_hz, 400)}")
        if imu is not None:
            o = imu.orientation
            yaw   = math.degrees(math.atan2(
                2*(o.w*o.z + o.x*o.y), 1 - 2*(o.y**2 + o.z**2)))
            pitch = math.degrees(math.asin(
                max(-1.0, min(1.0, 2*(o.w*o.y - o.z*o.x)))))
            roll  = math.degrees(math.atan2(
                2*(o.w*o.x + o.y*o.z), 1 - 2*(o.x**2 + o.y**2)))
            a = imu.linear_acceleration
            g = imu.angular_velocity
            lines.append(
                f"  {_DIM}YPR{_RST}  "
                f"Y={_W}{yaw:8.2f}\u00b0{_RST}  "
                f"P={_W}{pitch:7.2f}\u00b0{_RST}  "
                f"R={_W}{roll:7.2f}\u00b0{_RST}"
            )
            lines.append(
                f"  {_DIM}Acc{_RST}  "
                f"x={_W}{a.x:7.3f}{_RST}  "
                f"y={_W}{a.y:7.3f}{_RST}  "
                f"z={_W}{a.z:7.3f}{_RST} m/s\u00b2"
            )
            lines.append(
                f"  {_DIM}Gyr{_RST}  "
                f"x={_W}{g.x:7.4f}{_RST}  "
                f"y={_W}{g.y:7.4f}{_RST}  "
                f"z={_W}{g.z:7.4f}{_RST} rad/s"
            )
        else:
            lines.append(f"  {_R}  \ub300\uae30 \uc911...{_RST}"); lines.append(""); lines.append("")

        lines.append(f"{_DIM}{'─'*W}{_RST}")

        # ── GPS ──────────────────────────────────────────────────────────
        lines.append(f"  {bar('GPS', _W)}  /gps/fix              {hz_str(gps_hz, 10)}")
        if gps is not None:
            st  = gps.status.status
            fc, fl = (_G, "FIX\u2713   ") if st >= 0 else (_R, "NO FIX ")
            cov   = gps.position_covariance
            h_acc = math.sqrt(cov[0]) if cov[0] > 0 else 0.0
            v_acc = math.sqrt(cov[8]) if cov[8] > 0 else 0.0
            lines.append(
                f"  {_DIM}Fix{_RST}  {fc}{_B}{fl}{_RST}   "
                f"HAcc={_W}{h_acc:.2f}m{_RST}  VAcc={_W}{v_acc:.2f}m{_RST}"
            )
            lines.append(
                f"  {_DIM}Pos{_RST}  "
                f"Lat={_W}{gps.latitude:12.7f}\u00b0{_RST}  "
                f"Lon={_W}{gps.longitude:13.7f}\u00b0{_RST}"
            )
            lines.append(f"  {_DIM}Alt{_RST}  {_W}{gps.altitude:8.2f} m{_RST}")
        else:
            lines.append(f"  {_R}  \ub300\uae30 \uc911...{_RST}"); lines.append(""); lines.append("")

        lines.append(f"{_DIM}{'─'*W}{_RST}")

        # ── Camera ───────────────────────────────────────────────────────
        lines.append(f"  {bar('CAM', _W)}  /camera/image_raw     {hz_str(cam_hz, 10)}")
        if cam_w > 0:
            lines.append(
                f"  {_DIM}Res{_RST}  {_W}{cam_w}\u00d7{cam_h}{_RST}  "
                f"enc={_W}{cam_enc}{_RST}"
            )
        else:
            lines.append(f"  {_R}  \ub300\uae30 \uc911...{_RST}")

        lines.append(f"{_DIM}{'─'*W}{_RST}")

        # ── Scout Mini ───────────────────────────────────────────────────
        lines.append(f"  {bar('SCOUT', _W)}  /scout/velocity       {hz_str(scout_hz, 10)}")
        if scout_vel is not None:
            batt   = scout_stat.get("battery_voltage_v", 0.0)
            vstate = scout_stat.get("vehicle_state", "--")
            cmode  = scout_stat.get("control_mode",  "--")
            bc = _G if batt >= 22.0 else (_Y if batt >= 19.0 else _R)
            lines.append(
                f"  {_DIM}Vel{_RST}  "
                f"Lin={_W}{scout_vel.linear.x:6.3f} m/s{_RST}  "
                f"Ang={_W}{scout_vel.angular.z:6.3f} rad/s{_RST}"
            )
            lines.append(
                f"  {_DIM}Sys{_RST}  "
                f"State={_W}{vstate:<16}{_RST}  "
                f"Mode={_W}{cmode}{_RST}"
            )
            lines.append(
                f"  {_DIM}Bat{_RST}  {bc}{_B}{batt:5.1f} V{_RST}"
            )
        else:
            lines.append(f"  {_R}  \ub300\uae30 \uc911...{_RST}"); lines.append(""); lines.append("")

        lines.append(f"{_DIM}{'─'*W}{_RST}")

        # ── LiDAR ────────────────────────────────────────────────────────
        lines.append(f"  {bar('LIDAR', _W)}  /points               {hz_str(lidar_hz, 10)}")
        if lidar_pts > 0:
            fields_str = " ".join(lidar_fields[:6])
            lines.append(
                f"  {_DIM}Pts{_RST}  {_W}{lidar_pts:,}{_RST} points/scan"
            )
            lines.append(
                f"  {_DIM}Fld{_RST}  {_DIM}{fields_str}{_RST}"
            )
        else:
            lines.append(f"  {_R}  대기 중...{_RST}"); lines.append("")

        # ── 푸터 ─────────────────────────────────────────────────────────
        lines.append(f"{_B}{_C}{'═'*W}{_RST}")

        return [f"{_CLEAR_LINE}{l}" for l in lines]

    def destroy_node(self) -> None:
        print(_SHOW_CURSOR, end="", flush=True)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = MonitorNode()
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
