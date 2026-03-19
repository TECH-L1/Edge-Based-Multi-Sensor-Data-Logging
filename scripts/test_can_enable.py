#!/usr/bin/env python3
"""Scout Mini CAN 제어 모드 활성화 테스트.

RC 리모컨 끄고 STANDBY 상태에서 실행:
  sudo chmod 666 /dev/bus/usb/001/008
  python3 test_can_enable.py

여러 CAN ID 후보를 순서대로 전송하고 /scout/status 변화를 관찰.
"""
import time
from gs_usb.gs_usb import GsUsb
from gs_usb.gs_usb_frame import GsUsbFrame
from gs_usb.constants import GS_CAN_MODE_NORMAL

# 후보 Enable 명령 (CAN ID, data, 설명)
CANDIDATES = [
    (0x421, [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], "MotionModeCmd mode=CAN"),
    (0x421, [0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], "MotionModeCmd mode=CAN v2"),
    (0x131, [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], "MotionModeCmdAlt 0x131"),
    (0x141, [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], "SysCmd enable_CAN 0x141"),
]

devs = GsUsb.scan()
if not devs:
    print("[ERROR] candleLight 장치를 찾을 수 없습니다.")
    print("        lsusb | grep 1d50 으로 버스/디바이스 번호 확인 후")
    print("        sudo chmod 666 /dev/bus/usb/XXX/YYY 실행하세요.")
    exit(1)

dev = devs[0]
dev.set_bitrate(500000)
dev.start(GS_CAN_MODE_NORMAL)
print(f"[OK] candleLight 연결됨  serial={dev.serial_number}")
print()
print("RC 리모컨이 꺼져 있고 control_mode=STANDBY 상태인지 확인하세요.")
print("다른 터미널에서: ros2 topic echo /scout/status --once")
print()
input("준비됐으면 Enter...")

for can_id, data, desc in CANDIDATES:
    frame = GsUsbFrame(can_id=can_id, data=data)
    dev.send(frame)
    print(f"[TX] 0x{can_id:03X}  data={[f'0x{b:02X}' for b in data]}  ({desc})")
    print("     → 다른 터미널에서 control_mode 확인: ros2 topic echo /scout/status --once")
    ans = input("     control_mode가 CAN으로 바뀌었나요? [y/n] ")
    if ans.strip().lower() == 'y':
        print(f"\n[SUCCESS] CAN ID 0x{can_id:03X}, data[0]=0x{data[0]:02X} 으로 CAN 모드 활성화 확인!")
        break
    print()
else:
    print("[FAIL] 후보 모두 실패. 매뉴얼 CAN Command Table 확인 필요.")

dev.stop()
