"""
Bridge SONIC ZMQ camera frames to a lightweight HTTP JPEG endpoint for PICO.

This process subscribes to the existing composed camera server and keeps only
the latest encoded JPEG in memory. A PICO-side native test app can poll
``/latest.jpg`` and display it as a passive texture without involving PICO
Browser or WebXR controller input.

Usage:
    python gear_sonic/scripts/run_pico_camera_bridge.py \\
        --camera-host localhost --camera-port 5555

Endpoints:
    http://<pc-ip>:8088/latest.jpg
    http://<pc-ip>:8088/status.json
"""

from __future__ import annotations

from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import socket
import threading
import time
from typing import Any, Literal
from urllib.parse import urlparse

import cv2
import numpy as np
import tyro

from gear_sonic.camera.composed_camera import ComposedCameraClientSensor


InputColor = Literal["rgb", "bgr"]


@dataclass
class PicoCameraBridgeConfig:
    """CLI config for the PICO camera HTTP bridge."""

    camera_host: str = "localhost"
    """Camera ZMQ server hostname."""

    camera_port: int = 5555
    """Camera ZMQ server port."""

    bind_host: str = "0.0.0.0"
    """HTTP bind address. Use 0.0.0.0 so PICO can connect over Wi-Fi."""

    http_port: int = 8088
    """HTTP port for /latest.jpg and /status.json."""

    fps: int = 20
    """Target frame polling/encoding rate."""

    max_width: int = 960
    """Maximum output width. Frames are downscaled preserving aspect ratio."""

    jpeg_quality: int = 70
    """JPEG quality from 1 to 100."""

    camera_name: str = "all"
    """Camera stream to publish, or 'all' to tile every detected stream."""

    input_color: InputColor = "rgb"
    """Interpret 3-channel camera arrays as rgb or bgr before JPEG encoding."""


class LatestFrameStore:
    """Thread-safe in-memory state shared by the camera loop and HTTP server."""

    def __init__(self):
        self._lock = threading.Lock()
        self.jpeg: bytes | None = None
        self.status: dict[str, Any] = {
            "ok": False,
            "message": "Waiting for first camera frame",
            "frame_count": 0,
            "camera_names": [],
            "selected_camera": None,
            "last_frame_unix": None,
            "last_frame_age_ms": None,
            "width": None,
            "height": None,
        }

    def update_frame(
        self,
        jpeg: bytes,
        *,
        camera_names: list[str],
        selected_camera: str,
        width: int,
        height: int,
    ) -> None:
        now = time.time()
        with self._lock:
            frame_count = int(self.status.get("frame_count", 0)) + 1
            self.jpeg = jpeg
            self.status.update(
                {
                    "ok": True,
                    "message": "OK",
                    "frame_count": frame_count,
                    "camera_names": camera_names,
                    "selected_camera": selected_camera,
                    "last_frame_unix": now,
                    "last_frame_age_ms": 0.0,
                    "width": width,
                    "height": height,
                }
            )

    def update_message(self, message: str, *, ok: bool | None = None) -> None:
        with self._lock:
            self.status["message"] = message
            if ok is not None:
                self.status["ok"] = ok

    def snapshot(self) -> tuple[bytes | None, dict[str, Any]]:
        with self._lock:
            status = dict(self.status)
            last_frame_unix = status.get("last_frame_unix")
            if last_frame_unix is not None:
                status["last_frame_age_ms"] = (time.time() - float(last_frame_unix)) * 1000.0
            return self.jpeg, status


def _get_local_ip() -> str:
    """Best-effort local LAN IP for the operator-facing startup message."""
    candidates: list[str] = []
    try:
        _hostname, _aliases, host_ips = socket.gethostbyname_ex(socket.gethostname())
        candidates.extend(host_ips)
    except OSError:
        pass

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(("8.8.8.8", 80))
            candidates.append(sock.getsockname()[0])
    except OSError:
        pass

    for candidate in candidates:
        try:
            ip = ipaddress.ip_address(candidate)
        except ValueError:
            continue
        if ip.version == 4 and ip.is_private and not ip.is_loopback:
            return candidate

    return "<pc-wifi-ip>"


def _to_bgr(image: np.ndarray, input_color: InputColor) -> np.ndarray:
    if image.ndim == 2:
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    if image.shape[2] == 4:
        if input_color == "rgb":
            return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    if input_color == "rgb":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image


def _resize_max_width(image_bgr: np.ndarray, max_width: int) -> np.ndarray:
    if max_width <= 0:
        return image_bgr
    height, width = image_bgr.shape[:2]
    if width <= max_width:
        return image_bgr
    scale = max_width / width
    return cv2.resize(image_bgr, (max_width, max(1, int(height * scale))))


def _make_canvas(
    images: dict[str, np.ndarray],
    camera_names: list[str],
    *,
    camera_name: str,
    max_width: int,
    input_color: InputColor,
) -> tuple[np.ndarray | None, str]:
    if camera_name != "all":
        image = images.get(camera_name)
        if image is None:
            return None, camera_name
        return _resize_max_width(_to_bgr(image, input_color), max_width), camera_name

    tiles = []
    for name in camera_names:
        image = images.get(name)
        if image is None:
            continue
        tile = _resize_max_width(_to_bgr(image, input_color), max_width)
        cv2.putText(
            tile,
            name,
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )
        tiles.append(tile)

    if not tiles:
        return None, "all"

    max_height = max(tile.shape[0] for tile in tiles)
    padded = []
    for tile in tiles:
        if tile.shape[0] < max_height:
            pad = np.zeros((max_height - tile.shape[0], tile.shape[1], 3), dtype=np.uint8)
            tile = np.vstack([tile, pad])
        padded.append(tile)
    return np.hstack(padded), "all"


def _camera_loop(config: PicoCameraBridgeConfig, store: LatestFrameStore) -> None:
    client = ComposedCameraClientSensor(server_ip=config.camera_host, port=config.camera_port)
    loop_period = 1.0 / max(1, config.fps)

    try:
        while True:
            start = time.monotonic()
            sample = client.read(blocking=False)
            if sample and sample.get("images"):
                images = sample["images"]
                camera_names = sorted(images.keys())
                canvas, selected_camera = _make_canvas(
                    images,
                    camera_names,
                    camera_name=config.camera_name,
                    max_width=config.max_width,
                    input_color=config.input_color,
                )
                if canvas is not None:
                    ok, encoded = cv2.imencode(
                        ".jpg",
                        canvas,
                        [int(cv2.IMWRITE_JPEG_QUALITY), int(config.jpeg_quality)],
                    )
                    if ok:
                        height, width = canvas.shape[:2]
                        store.update_frame(
                            encoded.tobytes(),
                            camera_names=camera_names,
                            selected_camera=selected_camera,
                            width=width,
                            height=height,
                        )
                    else:
                        store.update_message("Failed to encode JPEG", ok=False)
                else:
                    store.update_message(
                        f"Camera '{config.camera_name}' not found. Available: {camera_names}",
                        ok=False,
                    )

            elapsed = time.monotonic() - start
            remaining = loop_period - elapsed
            if remaining > 0:
                time.sleep(remaining)
    finally:
        client.close()


def _make_handler(store: LatestFrameStore) -> type[BaseHTTPRequestHandler]:
    class PicoCameraBridgeHandler(BaseHTTPRequestHandler):
        server_version = "PicoCameraBridge/1.0"

        def do_GET(self) -> None:  # noqa: N802 - stdlib handler API
            path = urlparse(self.path).path
            jpeg, status = store.snapshot()

            if path in ("/", "/status.json"):
                body = json.dumps(status, indent=2, sort_keys=True).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/latest.jpg":
                if jpeg is None:
                    body = b"No camera frame available yet\n"
                    self.send_response(503)
                    self.send_header("Content-Type", "text/plain")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.end_headers()
                self.wfile.write(jpeg)
                return

            self.send_error(404, "Not found")

        def log_message(self, format: str, *args: Any) -> None:
            return

    return PicoCameraBridgeHandler


def main(config: PicoCameraBridgeConfig) -> None:
    store = LatestFrameStore()
    camera_thread = threading.Thread(target=_camera_loop, args=(config, store), daemon=True)
    camera_thread.start()

    httpd = ThreadingHTTPServer((config.bind_host, config.http_port), _make_handler(store))
    local_ip = _get_local_ip()
    print("PICO camera bridge running.")
    print(f"  Camera source: tcp://{config.camera_host}:{config.camera_port}")
    print(f"  Latest JPEG:   http://{local_ip}:{config.http_port}/latest.jpg")
    print(f"  Status JSON:   http://{local_ip}:{config.http_port}/status.json")
    print("Press Ctrl+C to stop.")

    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        print("\nStopping PICO camera bridge...")
    finally:
        httpd.shutdown()
        httpd.server_close()


if __name__ == "__main__":
    main(tyro.cli(PicoCameraBridgeConfig))
