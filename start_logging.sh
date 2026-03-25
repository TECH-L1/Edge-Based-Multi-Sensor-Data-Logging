#!/bin/bash
# start_logging.sh — Multi-sensor logging launcher
# Usage: bash start_logging.sh

WS_DIR=/home/asecorin/Desktop/Multi_sensor_logging_ROS_260314
VENV_SITE=/home/asecorin/Desktop/data/.venv/lib/python3.10/site-packages
VN_SDK=/home/asecorin/Desktop/data/vectornav_logger/vectornav-sdk-1-2-0/python/build/lib.linux-aarch64-cpython-310

# ── ROS2 환경 로드 (set -u 적용 전에 source — ROS setup.bash에 미초기화 변수 있음) ──
source /opt/ros/humble/setup.bash
if [[ ! -f "${WS_DIR}/install/setup.bash" ]]; then
    echo "[ERROR] install/setup.bash 없음 → colcon build 먼저 실행"
    exit 1
fi
source "${WS_DIR}/install/setup.bash"

set -euo pipefail

# ── Python 경로: 시스템 cv2(GStreamer=YES) + numpy 1.x 우선, venv는 후순위 ──
# venv의 numpy 2.x가 시스템 cv2를 오버라이드하면 GStreamer 파이프라인 실패
export PYTHONPATH="/usr/lib/python3/dist-packages:${VN_SDK}:${PYTHONPATH:-}:${VENV_SITE}"

# ── ros2 launch용 libexec 심볼릭 링크 생성 ──────────────────────────────────
# ament_python + pip install → bin/ 에만 설치됨, launch는 lib/<pkg>/ 에서 탐색
_LIBEXEC="${WS_DIR}/install/multi_sensor_logging/lib/multi_sensor_logging"
_BIN="${WS_DIR}/install/multi_sensor_logging/bin"
mkdir -p "${_LIBEXEC}"
for _node in imu_node gps_node camera_node monitor_node scout_node; do
    ln -sf "${_BIN}/${_node}" "${_LIBEXEC}/${_node}" 2>/dev/null || true
done

# ── 권한 및 환경 ────────────────────────────────────────────────────────────
sudo -v
sudo chmod a+rw /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true

# ── candleLight USB-CAN (gs_usb libusb 직접 접근 — 커널 can0 불필요) ────────
# Jetson 커널에 CONFIG_CAN_GS_USB 미설정 → socketcan can0 사용 불가
# scout_node.py가 gs_usb Python 라이브러리로 USB 장치에 직접 접근
echo "[INFO] candleLight USB-CAN: gs_usb libusb 모드 (can0 설정 생략)"
# usb candleLight 장치 접근 권한 부여 (1d50:606f)
sudo chmod a+rw /dev/bus/usb/*/*  2>/dev/null || true
export QT_LOGGING_RULES="*.warning=false"
echo "GPS: --" > /tmp/gps_fix_status

# ── ModemManager 정지 (GPS 포트 충돌 방지) ──────────────────────────────────
_MODEM_STOPPED=0
if systemctl is-active --quiet ModemManager 2>/dev/null; then
    sudo systemctl stop ModemManager
    _MODEM_STOPPED=1
fi

# ── 이전 프로세스 정리 ──────────────────────────────────────────────────────
pkill -f "multi_sensor_logging" 2>/dev/null || true
pkill -f "ros2 bag record"      2>/dev/null || true
pkill -f "os_driver"            2>/dev/null || true
sleep 1

# ── 종료 핸들러 ─────────────────────────────────────────────────────────────
cleanup() {
    echo ""
    echo "[INFO] Stopping..."
    pkill -TERM -f "ros2 bag record"      2>/dev/null || true
    pkill -TERM -f "multi_sensor_logging" 2>/dev/null || true
    sleep 2
    pkill -KILL -f "ros2 bag record"      2>/dev/null || true
    pkill -KILL -f "multi_sensor_logging" 2>/dev/null || true
    rm -f /tmp/gps_fix_status
    [[ "${_MODEM_STOPPED}" == "1" ]] && sudo systemctl start ModemManager 2>/dev/null || true
}
trap cleanup SIGINT SIGTERM

echo "[INFO] ros2 launch multi_sensor_logging logging.launch.py"
echo "[INFO] Ctrl+C 로 중단"
ros2 launch multi_sensor_logging logging.launch.py
