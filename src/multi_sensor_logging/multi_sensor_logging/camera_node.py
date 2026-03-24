"""camera_node.py — ArduCam ROS2 node for Jetson Orin.

Captures 848×480 @ 30 fps via GStreamer MJPG pipeline.
Writes MP4 (nvv4l2h264enc HW → mp4v SW fallback) + timestamp CSV.
Publishes sensor_msgs/Image to /camera/image_raw every 3rd frame (~10 Hz).

3-thread pipeline:
  Capture  →[raw_q]→  Write (VideoWriter + CSV)  →[pub_q]→  Publish (ROS)
"""
from __future__ import annotations

import csv
import queue
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as RosImage


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_node")

        self.declare_parameter("session_dir", "")
        self.declare_parameter("device",      0)
        self.declare_parameter("fps",         15)
        self.declare_parameter("width",       848)
        self.declare_parameter("height",      480)

        self._pub  = self.create_publisher(RosImage, "/camera/image_raw", 10)
        self._stop = False

        session_dir  = self.get_parameter("session_dir").get_parameter_value().string_value
        self._device = self.get_parameter("device").get_parameter_value().integer_value
        self._fps    = self.get_parameter("fps").get_parameter_value().integer_value
        self._width  = self.get_parameter("width").get_parameter_value().integer_value
        self._height = self.get_parameter("height").get_parameter_value().integer_value

        self._session_dir = Path(session_dir) if session_dir else Path(".")
        self._session_dir.mkdir(parents=True, exist_ok=True)
        self._ts = datetime.now().strftime("%Y%m%d_%H%M%S")

        self.get_logger().info(f"device={self._device}  {self._width}x{self._height}@{self._fps}fps")
        self.get_logger().info(f"session → {self._session_dir.resolve()}")

        self._raw_q: queue.Queue = queue.Queue(maxsize=4)
        self._pub_q: queue.Queue = queue.Queue(maxsize=1)

        self._pub_thread  = threading.Thread(target=self._publish_loop, daemon=True)
        self._write_thread = threading.Thread(target=self._write_loop,  daemon=True)
        self._cap_thread  = threading.Thread(target=self._capture_loop, daemon=True)

        self._pub_thread.start()
        self._write_thread.start()
        self._cap_thread.start()

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _open_capture(self) -> cv2.VideoCapture:
        """GStreamer MJPG (5회 재시도) → V4L2 MJPG 폴백."""
        gst = (
            f"v4l2src device=/dev/video{self._device} "
            f"! image/jpeg,width={self._width},height={self._height},framerate={self._fps}/1 "
            f"! jpegdec ! videoconvert ! video/x-raw,format=BGR "
            f"! appsink drop=true"
        )
        time.sleep(0.5)
        delays = [1.0, 1.5, 2.0, 2.0]
        for attempt in range(5):
            cap = cv2.VideoCapture(gst, cv2.CAP_GSTREAMER)
            if cap.isOpened():
                self.get_logger().info("backend: GStreamer MJPG")
                return cap
            cap.release()
            if attempt < 4:
                self.get_logger().warn(f"GStreamer attempt {attempt+1} failed, retry {delays[attempt]:.1f}s")
                time.sleep(delays[attempt])

        self.get_logger().warn("GStreamer failed → V4L2 fallback")
        cap = cv2.VideoCapture(self._device, cv2.CAP_V4L2)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH,  self._width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            cap.set(cv2.CAP_PROP_FPS, self._fps)
            fourcc_int = int(cap.get(cv2.CAP_PROP_FOURCC))
            fourcc_str = "".join(chr((fourcc_int >> 8*i) & 0xFF) for i in range(4))
            self.get_logger().info(f"backend: V4L2 FOURCC={fourcc_str!r}")
        return cap

    def _open_writer(self, w: int, h: int) -> tuple[cv2.VideoWriter, Path]:
        """nvv4l2h264enc (HW) → mp4v (SW) → MJPG 순으로 VideoWriter 선택."""
        # 1순위: Jetson HW H.264 (NV12 포맷 — nvv4l2h264enc 요구사항)
        hw_path = self._session_dir / f"camera{self._device}_{self._ts}.mp4"
        gst_hw = (
            f"appsrc ! videoconvert ! video/x-raw,format=NV12 "
            f"! nvv4l2h264enc bitrate=8000000 preset-level=1 "
            f"! h264parse ! qtmux ! filesink location={hw_path}"
        )
        vw = cv2.VideoWriter(gst_hw, cv2.CAP_GSTREAMER, 0, self._fps, (w, h))
        if vw.isOpened():
            self.get_logger().info(f"encoder: nvv4l2h264enc (HW) → {hw_path.name}")
            return vw, hw_path
        vw.release()

        # 2순위: SW MPEG-4
        sw_path = self._session_dir / f"camera{self._device}_{self._ts}.mp4"
        vw = cv2.VideoWriter(str(sw_path), cv2.VideoWriter_fourcc(*"mp4v"),
                             self._fps, (w, h))
        if vw.isOpened():
            self.get_logger().info(f"encoder: mp4v (SW) → {sw_path.name}")
            return vw, sw_path
        vw.release()

        # 3순위: MJPG AVI
        avi_path = self._session_dir / f"camera{self._device}_{self._ts}.avi"
        vw = cv2.VideoWriter(str(avi_path), cv2.VideoWriter_fourcc(*"MJPG"),
                             self._fps, (w, h))
        if vw.isOpened():
            self.get_logger().info(f"encoder: MJPG AVI (SW) → {avi_path.name}")
            return vw, avi_path
        vw.release()

        raise RuntimeError("VideoWriter 열기 실패 (nvv4l2h264enc / mp4v / MJPG 모두 실패)")

    # ------------------------------------------------------------------
    # Thread 1: Capture
    # ------------------------------------------------------------------

    def _capture_loop(self) -> None:
        cap = self._open_capture()
        if not cap.isOpened():
            self.get_logger().error(f"Cannot open /dev/video{self._device}")
            return

        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(f"capture: {w}x{h} @ {cap.get(cv2.CAP_PROP_FPS):.0f}fps")

        frame_idx = 0
        try:
            while not self._stop:
                ret, frame = cap.read()
                if not ret:
                    self.get_logger().warn("cap.read() failed — disconnected?")
                    break
                ts_ns = time.time_ns()
                try:
                    self._raw_q.put_nowait((frame, ts_ns, frame_idx, w, h))
                except queue.Full:
                    pass  # write thread busy → drop frame
                frame_idx += 1
        finally:
            cap.release()

    # ------------------------------------------------------------------
    # Thread 2: Write (VideoWriter + CSV)
    # ------------------------------------------------------------------

    def _write_loop(self) -> None:
        try:
            first = self._raw_q.get(timeout=15.0)
        except queue.Empty:
            self.get_logger().error("Timed out waiting for first frame")
            return

        _, _, _, w, h = first
        try:
            self._raw_q.put(first, timeout=1.0)
        except queue.Full:
            pass

        vw, video_path = self._open_writer(w, h)
        csv_path = self._session_dir / f"camera_timestamps{self._device}_{self._ts}.csv"

        start_ns: int | None = None
        prev_log_ns: int = 0

        try:
            with open(csv_path, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["frame_idx", "timestamp_ns", "timestamp_iso"])

                while not self._stop:
                    try:
                        frame, ts_ns, frame_idx, w, h = self._raw_q.get(timeout=0.5)
                    except queue.Empty:
                        continue

                    if start_ns is None:
                        start_ns = ts_ns

                    vw.write(frame)
                    writer.writerow([
                        frame_idx,
                        ts_ns,
                        datetime.fromtimestamp(ts_ns / 1e9).isoformat(),
                    ])
                    if frame_idx % 30 == 0:
                        f.flush()

                    # 5초마다 FPS 로그
                    if ts_ns - prev_log_ns >= 5_000_000_000:
                        elapsed = (ts_ns - start_ns) / 1e9
                        fps = frame_idx / elapsed if elapsed > 0 else 0
                        self.get_logger().info(
                            f"frame {frame_idx:7d}  {fps:.1f}fps  "
                            f"elapsed {int(elapsed//60):02d}:{elapsed%60:05.2f}"
                        )
                        prev_log_ns = ts_ns

                    # 3프레임마다 ROS 발행용 큐에 전달
                    if frame_idx % 3 == 0:
                        try:
                            self._pub_q.put_nowait((frame.copy(), ts_ns, w, h))
                        except queue.Full:
                            pass
        finally:
            vw.release()
            self.get_logger().info(f"stopped. video → {video_path}")

    # ------------------------------------------------------------------
    # Thread 3: Publish
    # ------------------------------------------------------------------

    def _publish_loop(self) -> None:
        while not self._stop:
            try:
                frame, ts_ns, w, h = self._pub_q.get(timeout=0.5)
            except queue.Full:
                continue
            except queue.Empty:
                continue
            try:
                msg = RosImage()
                msg.header.stamp.sec     = ts_ns // 10**9
                msg.header.stamp.nanosec = ts_ns %  10**9
                msg.header.frame_id      = "camera"
                msg.height, msg.width    = h, w
                msg.encoding             = "bgr8"
                msg.is_bigendian         = 0
                msg.step                 = w * 3
                msg.data                 = frame.tobytes()
                self._pub.publish(msg)
            except Exception:
                pass

    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        self._stop = True
        self._cap_thread.join(timeout=3.0)
        self._write_thread.join(timeout=5.0)
        self._pub_thread.join(timeout=3.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = CameraNode()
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
