# Edge-Based Multi-Sensor Data Logging

ROS2 Humble 기반 멀티센서 실시간 로깅 시스템 (Jetson Orin NX).
모든 센서 데이터를 MCAP 포맷으로 동기 기록하며, Foxglove Studio / RViz2 시각화를 지원합니다.

📓 [Working Log (Notion)](https://www.notion.so/Working-log_feat-Claude-Agent-Edge-Based-Multi-Sensor-Data-Logging-and-ROS2-Compatible-MCAP-Pipeline-31b42e9f7cb280378276c17abf39f53c?source=copy_link)

<img width="1920" height="992" alt="77a1b9f658b97246659b01349a8ba32e" src="https://github.com/user-attachments/assets/5e66fa3a-2870-4b22-8559-dbf1ed1312c9" />

---

## 센서 구성

| 센서 | 모델 | 인터페이스 | 토픽 | Hz |
|------|------|-----------|------|----|
| IMU | VectorNav VN-100T | USB `/dev/ttyUSB0` | `/imu/data` | 400 |
| GPS | u-blox EVK-M91 | USB `/dev/ttyACM0` | `/gps/fix` | 10 |
| Camera | ArduCam OV9782 | USB `/dev/video0` | `/camera/image_raw` | 30 |
| LiDAR | Ouster OS1-16-A2 | LAN (169.254.80.145) | `/points`, `/imu` | 10 |
| Robot | Scout Mini | CAN (candleLight USB) | `/scout/velocity`, `/scout/status` | 30 |

---

## 소프트웨어 스택

- **OS:** Ubuntu 22.04 LTS (JetPack 5.x, aarch64)
- **ROS2:** Humble Hawksbill
- **저장 포맷:** MCAP (`ros2 bag record`)
- **LiDAR 드라이버:** ouster-ros ros2-v0.12.0 (소스 빌드, FW v2.0+ 지원)
- **시각화:** Foxglove Bridge (port 8765) / RViz2

---

## 빌드

```bash
cd ~/Desktop/Multi_sensor_logging_ROS_260314
colcon build --symlink-install
source install/setup.bash
```

---

## 실행

```bash
# 전체 시스템 실행
bash start_logging.sh

# 모니터 (별도 터미널)
bash monitor.sh
```

### LiDAR 네트워크 설정 (재부팅 후 필요)

```bash
sudo ip addr add 169.254.1.100/16 dev enP7p1s0
sudo ip route add 169.254.80.145/32 dev enP7p1s0
```

---

## 출력 구조

```
sessions/YYYYMMDD_HHMMSS/
├── bag/
│   └── bag_0.mcap        ← 전 센서 통합 (IMU·GPS·Camera·LiDAR)
├── basic_log_*.csv       ← IMU 400Hz
├── gps_log_*.csv         ← GPS 10Hz
├── camera_*.mp4          ← 영상 30fps
└── scout_*.csv           ← CAN 데이터
```

---

## 시각화

**Foxglove Studio (권장)**
```
ws://192.168.0.4:8765
```

**RViz2**
```bash
rviz2
# Fixed Frame → os_lidar
# Add → PointCloud2 → /points → Reliability: Best Effort
```
