#!/usr/bin/env python3
"""Bridge Gazebo Sim camera frames (gz-transport) to QGroundControl UDP H.264 video.

Subscribes to a Gazebo ``gz.msgs.Image`` topic (default ``/gz_5620/downward_camera/image``),
optionally draws a lightweight coaxial targeting reticle (aligned to the dropper nozzle axis),
and streams low-latency RTP/H.264 packets to QGroundControl (default ``127.0.0.1:5600``).

Usage:
    ros2 run agri_replant_sim qgc_video_bridge
    ros2 run agri_replant_sim qgc_video_bridge --topic /gz_5620/downward_camera/image --udp-port 5600
"""

from __future__ import annotations

import argparse
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Optional

# Match px4_sim_launcher.py's GZ_IP default so gz-transport discovers localhost
# topics reliably regardless of active Wi-Fi/Ethernet interfaces.
os.environ.setdefault("GZ_IP", "127.0.0.1")

from gz.msgs10 import image_pb2
from gz.transport13 import Node
from PIL import Image, ImageDraw, ImageFont


def _load_hud_font(size: int = 15) -> ImageFont.ImageFont:
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
    ]
    for path in candidates:
        if os.path.isfile(path):
            try:
                return ImageFont.truetype(path, size)
            except OSError:
                pass
    return ImageFont.load_default()


def _draw_targeting_overlay(
    rgb_bytes: bytes,
    width: int,
    height: int,
    fps_actual: float,
    font: ImageFont.ImageFont,
) -> bytes:
    """Draw a subtle coaxial targeting reticle + telemetry badge without blocking the center dot."""
    im = Image.frombytes("RGB", (width, height), rgb_bytes)
    draw = ImageDraw.Draw(im)

    cx = width // 2
    cy = height // 2

    # At 2.0 m flight altitude (camera z ~= 2.13 m) with 70 deg HFOV & 960 px width:
    # scale ~= 320 px/m -> 4 cm drop tolerance radius ~= 13 px, 15 cm ring ~= 48 px.
    scale_factor = width / 960.0
    r_tol = max(8, int(round(13 * scale_factor)))
    r_outer = max(24, int(round(48 * scale_factor)))
    gap = r_tol + max(4, int(round(4 * scale_factor)))
    arm = max(36, int(round(78 * scale_factor)))

    reticle_shadow = (0, 0, 0)
    reticle_color = (46, 255, 130)  # High-contrast emerald green on mud/paddy
    ring_color = (255, 224, 70)     # Warm amber for inner 4 cm tolerance circle

    # Shadow pass (+1 px) for crisp visibility over both bright concrete and dark water
    for dx, dy, col, lw in ((1, 1, reticle_shadow, 2), (0, 0, reticle_color, 2)):
        draw.line([(cx - arm + dx, cy + dy), (cx - gap + dx, cy + dy)], fill=col, width=lw)
        draw.line([(cx + gap + dx, cy + dy), (cx + arm + dx, cy + dy)], fill=col, width=lw)
        draw.line([(cx + dx, cy - arm + dy), (cx + dx, cy - gap + dy)], fill=col, width=lw)
        draw.line([(cx + dx, cy + gap + dy), (cx + dx, cy + arm + dy)], fill=col, width=lw)
        draw.ellipse(
            [(cx - r_outer + dx, cy - r_outer + dy), (cx + r_outer + dx, cy + r_outer + dy)],
            outline=col,
            width=1,
        )

    # Inner 4 cm drop-zone tolerance ring (open center so target marker remains clearly visible)
    draw.ellipse(
        [(cx - r_tol + 1, cy - r_tol + 1), (cx + r_tol + 1, cy + r_tol + 1)],
        outline=reticle_shadow,
        width=2,
    )
    draw.ellipse(
        [(cx - r_tol, cy - r_tol), (cx + r_tol, cy + r_tol)],
        outline=ring_color,
        width=2,
    )

    # Forward (+X nose) chevron indicator at top of reticle
    tip_y = cy - arm - max(10, int(round(14 * scale_factor)))
    chev = max(6, int(round(8 * scale_factor)))
    draw.polygon(
        [(cx, tip_y), (cx - chev, tip_y + chev + 2), (cx + chev, tip_y + chev + 2)],
        fill=reticle_color,
        outline=reticle_shadow,
    )

    # Compact status badge at top-left
    label = f"gz_5620 TARGET CAM  |  {width}x{height}  |  {fps_actual:4.1f} fps  |  R=4cm@2m"
    pad_x, pad_y = 10, 6
    bbox = draw.textbbox((0, 0), label, font=font)
    tw = bbox[2] - bbox[0]
    th = bbox[3] - bbox[1]
    draw.rectangle([(10, 10), (10 + tw + 2 * pad_x, 10 + th + 2 * pad_y)], fill=(15, 23, 42))
    draw.text((10 + pad_x, 10 + pad_y), label, fill=(226, 255, 238), font=font)

    return im.tobytes()


class GzToQgcVideoBridge:
    """Streams Gazebo RGB camera frames to QGroundControl via GStreamer RTP/H.264."""

    def __init__(
        self,
        topic: str,
        udp_host: str,
        udp_port: int,
        fps: int,
        bitrate_kbps: int,
        overlay: bool,
    ) -> None:
        self.topic = topic
        self.udp_host = udp_host
        self.udp_port = udp_port
        self.fps = max(1, int(fps))
        self.bitrate_kbps = max(200, int(bitrate_kbps))
        self.overlay = overlay

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._gst_proc: Optional[subprocess.Popen[bytes]] = None
        self._width: int = 0
        self._height: int = 0
        self._frame_count: int = 0
        self._last_fps_t: float = time.monotonic()
        self._last_fps_frames: int = 0
        self._fps_actual: float = float(self.fps)
        self._last_frame_rx_t: float = 0.0
        self._font = _load_hud_font(15)
        self._node = Node()

    def _start_gst(self, width: int, height: int) -> None:
        self._stop_gst()
        gst_bin = shutil.which("gst-launch-1.0")
        if not gst_bin:
            raise RuntimeError("未找到 gst-launch-1.0，请安装 gstreamer1.0-tools")

        frame_bytes = width * height * 3
        cmd = [
            gst_bin,
            "-q",
            "fdsrc",
            f"blocksize={frame_bytes}",
            "!",
            "rawvideoparse",
            "format=rgb",
            f"width={width}",
            f"height={height}",
            f"framerate={self.fps}/1",
            "!",
            "videoconvert",
            "!",
            "video/x-raw,format=I420",
            "!",
            "x264enc",
            "tune=zerolatency",
            "speed-preset=ultrafast",
            f"bitrate={self.bitrate_kbps}",
            f"key-int-max={max(10, self.fps)}",
            "bframes=0",
            "!",
            "video/x-h264,profile=constrained-baseline",
            "!",
            "rtph264pay",
            "config-interval=1",
            "pt=96",
            "!",
            "udpsink",
            f"host={self.udp_host}",
            f"port={self.udp_port}",
            "sync=false",
            "async=false",
        ]
        self._gst_proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            close_fds=True,
        )
        self._width = width
        self._height = height
        print(
            f"[qgc_video_bridge] 已启动 H.264 推流: {self.topic} ({width}x{height} @ {self.fps}fps) "
            f"-> udp://{self.udp_host}:{self.udp_port} (overlay={'ON' if self.overlay else 'OFF'})",
            flush=True,
        )

    def _stop_gst(self) -> None:
        proc = self._gst_proc
        self._gst_proc = None
        if proc is None:
            return
        try:
            if proc.stdin and not proc.stdin.closed:
                proc.stdin.close()
        except OSError:
            pass
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=1.0)

    def _extract_rgb(self, msg: image_pb2.Image) -> Optional[bytes]:
        w, h = int(msg.width), int(msg.height)
        if w <= 0 or h <= 0 or not msg.data:
            return None
        fmt = int(msg.pixel_format_type)
        raw = bytes(msg.data)
        if fmt == image_pb2.RGB_INT8:
            expected = w * h * 3
            if len(raw) == expected:
                return raw
            # Handle padded row stride if step > w*3
            step = int(msg.step)
            if step > w * 3 and len(raw) >= step * h:
                return b"".join(raw[row * step : row * step + w * 3] for row in range(h))
            return None
        if fmt == image_pb2.RGBA_INT8 and len(raw) >= w * h * 4:
            im = Image.frombytes("RGBA", (w, h), raw[: w * h * 4]).convert("RGB")
            return im.tobytes()
        return None

    def _on_image(self, msg: image_pb2.Image) -> None:
        if self._stop_event.is_set():
            return
        rgb = self._extract_rgb(msg)
        if rgb is None:
            return

        w, h = int(msg.width), int(msg.height)
        now = time.monotonic()
        self._frame_count += 1
        self._last_frame_rx_t = now
        if self._frame_count == 1:
            self._last_fps_t = now
            self._last_fps_frames = 1
            self._fps_actual = float(self.fps)
        else:
            dt = now - self._last_fps_t
            if dt >= 1.0:
                self._fps_actual = (self._frame_count - self._last_fps_frames) / dt
                self._last_fps_t = now
                self._last_fps_frames = self._frame_count

        if self.overlay:
            rgb = _draw_targeting_overlay(rgb, w, h, self._fps_actual, self._font)

        with self._lock:
            if self._stop_event.is_set():
                return
            if self._gst_proc is None or self._gst_proc.poll() is not None or w != self._width or h != self._height:
                self._start_gst(w, h)
            proc = self._gst_proc
            if proc is not None and proc.stdin is not None:
                try:
                    proc.stdin.write(rgb)
                    proc.stdin.flush()
                except BrokenPipeError:
                    err = b""
                    if proc.stderr is not None:
                        try:
                            err = proc.stderr.read()
                        except OSError:
                            pass
                    if err:
                        sys.stderr.write(
                            f"[qgc_video_bridge] GStreamer 管道中断，将自动重连: "
                            f"{err.decode('utf-8', errors='replace').strip()}\n"
                        )
                    self._stop_gst()

    def run(self) -> int:
        def _handle_signal(signum: int, _frame: object) -> None:
            print(f"\n[qgc_video_bridge] 收到退出信号 ({signum})，正在停止视频推流...", flush=True)
            self._stop_event.set()

        signal.signal(signal.SIGINT, _handle_signal)
        signal.signal(signal.SIGTERM, _handle_signal)

        ok = self._node.subscribe(image_pb2.Image, self.topic, self._on_image)
        if not ok:
            sys.stderr.write(f"[qgc_video_bridge] 错误: 无法订阅 Gazebo 话题 {self.topic}\n")
            return 1

        print(
            f"[qgc_video_bridge] 等待 Gazebo 机腹摄像头画面 ({self.topic}) -> QGC UDP {self.udp_host}:{self.udp_port} ...",
            flush=True,
        )
        try:
            while not self._stop_event.is_set():
                time.sleep(0.2)
        finally:
            self._stop_event.set()
            with self._lock:
                self._stop_gst()
        return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--topic",
        default="/gz_5620/downward_camera/image",
        help="Gazebo Sim 相机图像话题（默认 /gz_5620/downward_camera/image）",
    )
    parser.add_argument("--udp-host", default="127.0.0.1", help="QGC 目标 IP（默认 127.0.0.1）")
    parser.add_argument("--udp-port", type=int, default=5600, help="QGC UDP H.264 端口（默认 5600）")
    parser.add_argument("--fps", type=int, default=20, help="编码帧率（默认 20，对齐 SDF update_rate）")
    parser.add_argument("--bitrate", type=int, default=2000, help="H.264 码率 kbps（默认 2000）")
    parser.add_argument(
        "--no-overlay",
        action="store_true",
        help="关闭机腹对靶十字准星与状态条叠加（输出原始纯画面）",
    )
    args = parser.parse_args(argv)

    bridge = GzToQgcVideoBridge(
        topic=args.topic,
        udp_host=args.udp_host,
        udp_port=args.udp_port,
        fps=args.fps,
        bitrate_kbps=args.bitrate,
        overlay=not args.no_overlay,
    )
    return bridge.run()


if __name__ == "__main__":
    raise SystemExit(main())
