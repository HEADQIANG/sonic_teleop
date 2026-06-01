"""
Bridge SONIC simulation camera frames to XRoboToolkit Remote Vision.

This script emulates the XRoboToolkit ZEDMINI sender control/data path:

1. Listen for the PICO app's Remote Vision OPEN_CAMERA command.
2. Read a selected SONIC composed-camera stream over ZMQ.
3. Encode frames as low-latency H.264.
4. Send each encoded packet to the PICO app with a 4-byte big-endian length
   prefix, matching XRoboToolkit-Orin-Video-Sender.

Typical use during simulation:

    python gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py \\
        --camera-host localhost \\
        --camera-port 5555 \\
        --camera-name ego_view \\
        --listen 0.0.0.0:13579

Then in PICO:
    Remote Vision -> ZEDMINI -> Listen -> enter the workstation IP.
"""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
import socket
import struct
import threading
import time
from typing import Literal

import av
import cv2
import numpy as np
import tyro

from gear_sonic.camera.composed_camera import ComposedCameraClientSensor


StereoMode = Literal["auto", "duplicate", "mono"]


@dataclass
class XRobotoolkitSimVideoSenderConfig:
    """Command-line configuration."""

    camera_host: str = "localhost"
    """SONIC composed-camera ZMQ host."""

    camera_port: int = 5555
    """SONIC composed-camera ZMQ port."""

    camera_name: str = "ego_view"
    """Camera stream name to send, e.g. ego_view, left_wrist, right_wrist, or all."""

    listen: str = "0.0.0.0:13579"
    """Control listen address used by XRoboToolkit ZEDMINI Remote Vision."""

    fallback_width: int = 2560
    """Output width before PICO sends an OPEN_CAMERA config."""

    fallback_height: int = 720
    """Output height before PICO sends an OPEN_CAMERA config."""

    fallback_fps: int = 30
    """Output FPS before PICO sends an OPEN_CAMERA config."""

    fallback_bitrate: int = 4_000_000
    """H.264 bitrate before PICO sends an OPEN_CAMERA config."""

    output_width: int | None = None
    """Force encoded output width instead of using the PICO-requested width."""

    output_height: int | None = None
    """Force encoded output height instead of using the PICO-requested height."""

    stereo_mode: StereoMode = "auto"
    """mono sends one image; duplicate repeats it side-by-side; auto adapts to PICO render_mode."""

    duplicate_render_modes: str = ""
    """Comma-separated PICO render_mode values that need side-by-side compensation in auto mode."""

    jpeg_input_color: Literal["rgb", "bgr"] = "rgb"
    """Interpret SONIC camera arrays as RGB or BGR before encoding."""

    test_pattern: bool = False
    """Stream a generated color-bar test frame instead of reading SONIC cameras."""

@dataclass
class CameraRequestData:
    width: int
    height: int
    fps: int
    bitrate: int
    enable_mv_hevc: int
    render_mode: int
    port: int
    camera: str
    ip: str


class ProtocolError(ValueError):
    pass


def _parse_host_port(value: str) -> tuple[str, int]:
    host, sep, port = value.rpartition(":")
    if not sep or not host:
        raise ValueError(f"Expected HOST:PORT, got {value!r}")
    return host, int(port)


def _read_exact(sock: socket.socket, size: int) -> bytes | None:
    chunks = []
    remaining = size
    while remaining > 0:
        chunk = sock.recv(remaining)
        if not chunk:
            return None
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _read_compact_string(data: bytes, offset: int) -> tuple[str, int]:
    if offset >= len(data):
        raise ProtocolError("Missing compact string length")
    length = data[offset]
    offset += 1
    if offset + length > len(data):
        raise ProtocolError("Compact string exceeds payload length")
    return data[offset : offset + length].decode("utf-8", errors="replace"), offset + length


def _parse_camera_request(data: bytes) -> CameraRequestData:
    if len(data) < 33:
        raise ProtocolError("Camera request is too short")
    if data[:2] != b"\xca\xfe":
        raise ProtocolError("Invalid camera request magic")
    version = data[2]
    if version != 1:
        raise ProtocolError(f"Unsupported camera request version {version}")

    fields = struct.unpack_from("<7i", data, 3)
    offset = 3 + 7 * 4
    camera, offset = _read_compact_string(data, offset)
    ip, offset = _read_compact_string(data, offset)

    return CameraRequestData(
        width=fields[0],
        height=fields[1],
        fps=fields[2],
        bitrate=fields[3],
        enable_mv_hevc=fields[4],
        render_mode=fields[5],
        port=fields[6],
        camera=camera,
        ip=ip,
    )


def _parse_network_protocol(body: bytes) -> tuple[str, bytes]:
    if len(body) < 8:
        raise ProtocolError("Network protocol body is too short")
    command_len = struct.unpack_from("<i", body, 0)[0]
    if command_len < 0 or 4 + command_len + 4 > len(body):
        raise ProtocolError("Invalid command length")
    command_start = 4
    command_end = command_start + command_len
    command = body[command_start:command_end].split(b"\x00", 1)[0].decode(
        "utf-8", errors="replace"
    )
    data_len = struct.unpack_from("<i", body, command_end)[0]
    data_start = command_end + 4
    data_end = data_start + data_len
    if data_len < 0 or data_end > len(body):
        raise ProtocolError("Invalid data length")
    return command, body[data_start:data_end]


def _receive_control_packet(sock: socket.socket) -> tuple[str, bytes] | None:
    header = _read_exact(sock, 4)
    if header is None:
        return None
    body_len = struct.unpack(">I", header)[0]
    body = _read_exact(sock, body_len)
    if body is None:
        return None
    return _parse_network_protocol(body)


def _to_bgr(image: np.ndarray, input_color: str) -> np.ndarray:
    if image.ndim == 2:
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    if image.shape[2] == 4:
        return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR if input_color == "rgb" else cv2.COLOR_BGRA2BGR)
    return cv2.cvtColor(image, cv2.COLOR_RGB2BGR) if input_color == "rgb" else image


def _resize_letterbox(image_bgr: np.ndarray, width: int, height: int) -> np.ndarray:
    src_h, src_w = image_bgr.shape[:2]
    scale = min(width / src_w, height / src_h)
    resized_w = max(1, int(src_w * scale))
    resized_h = max(1, int(src_h * scale))
    resized = cv2.resize(image_bgr, (resized_w, resized_h), interpolation=cv2.INTER_AREA)
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    x0 = (width - resized_w) // 2
    y0 = (height - resized_h) // 2
    canvas[y0 : y0 + resized_h, x0 : x0 + resized_w] = resized
    return canvas


def _label(image_bgr: np.ndarray, text: str) -> np.ndarray:
    image_bgr = image_bgr.copy()
    cv2.putText(
        image_bgr,
        text,
        (14, 32),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (0, 255, 0),
        2,
        cv2.LINE_AA,
    )
    return image_bgr


def _compose_all_cameras(
    images: dict[str, np.ndarray],
    *,
    width: int,
    height: int,
    input_color: str,
) -> np.ndarray | None:
    """Compose global + ego/wrist cameras into one mono canvas."""
    available = {name: _to_bgr(image, input_color) for name, image in images.items()}

    if "global_view" in available:
        canvas = np.zeros((height, width, 3), dtype=np.uint8)

        row_order = [
            name for name in ("left_wrist", "global_view", "ego_view", "right_wrist") if name in available
        ]
        row_order.extend(
            sorted(
                name
                for name in available
                if name not in row_order
            )
        )
        row_order = row_order[:4]

        if not row_order:
            return canvas

        tile_w = width // len(row_order)
        x0 = 0
        for idx, name in enumerate(row_order):
            x1 = width if idx == len(row_order) - 1 else x0 + tile_w
            canvas[0:height, x0:x1] = _resize_letterbox(
                _label(available[name], name),
                x1 - x0,
                height,
            )
            x0 = x1

        return canvas

    ordered = [name for name in ("left_wrist", "ego_view", "right_wrist") if name in available]
    ordered.extend(sorted(name for name in available if name not in ordered))

    if not ordered:
        return None

    if len(ordered) == 1:
        return _label(available[ordered[0]], ordered[0])

    if len(ordered) == 2:
        tile_w = width // 2
        left = _resize_letterbox(_label(available[ordered[0]], ordered[0]), tile_w, height)
        right = _resize_letterbox(_label(available[ordered[1]], ordered[1]), width - tile_w, height)
        return np.hstack([left, right])

    ego_name = "ego_view" if "ego_view" in available else ordered[0]
    side_names = [name for name in ("left_wrist", "right_wrist") if name in available]
    side_names.extend(name for name in ordered if name not in side_names and name != ego_name)
    side_names = side_names[:2]

    tile_w = width // 2
    tile_h = height // 2
    canvas = np.zeros((height, width, 3), dtype=np.uint8)

    ego = _resize_letterbox(_label(available[ego_name], ego_name), tile_w, tile_h)
    ego_x0 = (width - tile_w) // 2
    canvas[0:tile_h, ego_x0 : ego_x0 + tile_w] = ego

    left = _resize_letterbox(_label(available[side_names[0]], side_names[0]), tile_w, height - tile_h)
    right = _resize_letterbox(
        _label(available[side_names[1]], side_names[1]),
        width - tile_w,
        height - tile_h,
    )
    canvas[tile_h:height, 0:tile_w] = left
    canvas[tile_h:height, tile_w:width] = right
    return canvas


def _format_output_frame(image_bgr: np.ndarray, width: int, height: int, stereo_mode: str) -> np.ndarray:
    if stereo_mode == "duplicate":
        half_width = max(1, width // 2)
        eye = _resize_letterbox(image_bgr, half_width, height)
        frame = np.hstack([eye, eye])
        if frame.shape[1] != width:
            frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
        return frame
    return _resize_letterbox(image_bgr, width, height)


def _make_test_pattern(width: int, height: int, frame_count: int) -> np.ndarray:
    colors = [
        (0, 0, 255),
        (0, 255, 0),
        (255, 0, 0),
        (0, 255, 255),
        (255, 0, 255),
        (255, 255, 0),
        (255, 255, 255),
        (0, 0, 0),
    ]
    frame = np.zeros((height, width, 3), dtype=np.uint8)
    bar_w = max(1, width // len(colors))
    for idx, color in enumerate(colors):
        x0 = idx * bar_w
        x1 = width if idx == len(colors) - 1 else min(width, (idx + 1) * bar_w)
        frame[:, x0:x1] = color

    y = int((frame_count * 7) % max(1, height))
    cv2.line(frame, (0, y), (width - 1, y), (0, 0, 0), 4)
    cv2.putText(
        frame,
        f"SONIC XRoboToolkit test {frame_count}",
        (32, min(height - 32, 72)),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.5,
        (0, 0, 0),
        4,
        cv2.LINE_AA,
    )
    return frame


def _parse_mode_set(value: str) -> set[int]:
    modes = set()
    for item in value.split(","):
        item = item.strip()
        if not item:
            continue
        modes.add(int(item))
    return modes


def _effective_stereo_mode(
    configured_mode: str,
    render_mode: int,
    duplicate_render_modes: set[int],
) -> str:
    if configured_mode != "auto":
        return configured_mode

    # XRoboToolkit can change how it interprets the same texture after A/B.
    # Some render modes need the same three-camera canvas packed into both
    # side-by-side halves to look identical in-headset. Keep the mapping
    # explicit because XRoboToolkit versions differ in render_mode numbering.
    return "duplicate" if render_mode in duplicate_render_modes else "mono"


class H264Encoder:
    def __init__(self, width: int, height: int, fps: int, bitrate: int):
        self.width = width
        self.height = height
        self.fps = max(1, fps)
        self.codec = av.CodecContext.create("libx264", "w")
        self.codec.width = width
        self.codec.height = height
        self.codec.time_base = Fraction(1, self.fps)
        self.codec.framerate = Fraction(self.fps, 1)
        self.codec.pix_fmt = "yuv420p"
        self.codec.bit_rate = max(300_000, bitrate)
        self.codec.options = {
            "preset": "ultrafast",
            "tune": "zerolatency",
            "profile": "baseline",
            "x264-params": "keyint=15:min-keyint=15:scenecut=0:repeat-headers=1",
        }
        self.codec.open()

    def encode(self, image_bgr: np.ndarray) -> list[bytes]:
        rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
        frame = av.VideoFrame.from_ndarray(rgb, format="rgb24")
        frame = frame.reformat(self.width, self.height, format="yuv420p")
        return [bytes(packet) for packet in self.codec.encode(frame)]

    def flush(self) -> list[bytes]:
        return [bytes(packet) for packet in self.codec.encode(None)]


class SimVideoSender:
    def __init__(self, config: XRobotoolkitSimVideoSenderConfig):
        self.config = config
        self.stop_event = threading.Event()
        self.stream_thread: threading.Thread | None = None
        self.stream_lock = threading.Lock()

    def serve(self) -> None:
        host, port = _parse_host_port(self.config.listen)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((host, port))
            server.listen(1)
            print(f"XRoboToolkit sim video sender listening on {host}:{port}")
            print("In PICO: Remote Vision -> ZEDMINI -> Listen -> enter this workstation IP")

            while not self.stop_event.is_set():
                conn, addr = server.accept()
                print(f"Control connection from {addr[0]}:{addr[1]}")
                with conn:
                    self._control_loop(conn)

    def _control_loop(self, conn: socket.socket) -> None:
        while not self.stop_event.is_set():
            try:
                packet = _receive_control_packet(conn)
            except ProtocolError as exc:
                print(f"Control protocol error: {exc}")
                return
            if packet is None:
                print("Control connection closed")
                self._stop_streaming()
                return

            command, data = packet
            print(f"Received control command: {command}")
            if command == "OPEN_CAMERA":
                request = _parse_camera_request(data)
                print(
                    "OPEN_CAMERA "
                    f"camera={request.camera} target={request.ip}:{request.port} "
                    f"size={request.width}x{request.height} fps={request.fps} "
                    f"bitrate={request.bitrate} render_mode={request.render_mode}"
                )
                self._start_streaming(request)
            elif command == "CLOSE_CAMERA":
                self._stop_streaming()
            else:
                print(f"Ignoring unknown control command: {command}")

    def _start_streaming(self, request: CameraRequestData) -> None:
        self._stop_streaming()
        self.stop_event.clear()
        self.stream_thread = threading.Thread(target=self._stream_loop, args=(request,), daemon=True)
        self.stream_thread.start()

    def _stop_streaming(self) -> None:
        with self.stream_lock:
            if self.stream_thread and self.stream_thread.is_alive():
                print("Stopping active stream")
                self.stop_event.set()
                self.stream_thread.join(timeout=2.0)
            self.stream_thread = None
            self.stop_event.clear()

    def _stream_loop(self, request: CameraRequestData) -> None:
        width = self.config.output_width or request.width or self.config.fallback_width
        height = self.config.output_height or request.height or self.config.fallback_height
        fps = request.fps or self.config.fallback_fps
        bitrate = request.bitrate or self.config.fallback_bitrate
        period = 1.0 / max(1, fps)
        duplicate_render_modes = _parse_mode_set(self.config.duplicate_render_modes)
        effective_stereo_mode = _effective_stereo_mode(
            self.config.stereo_mode,
            request.render_mode,
            duplicate_render_modes,
        )
        print(
            f"Using layout mode={effective_stereo_mode} "
            f"(configured={self.config.stereo_mode}, render_mode={request.render_mode}, "
            f"duplicate_render_modes={sorted(duplicate_render_modes)})"
        )

        client = None
        if not self.config.test_pattern:
            client = ComposedCameraClientSensor(
                server_ip=self.config.camera_host,
                port=self.config.camera_port,
            )
        encoder = H264Encoder(width=width, height=height, fps=fps, bitrate=bitrate)

        try:
            with socket.create_connection((request.ip, request.port), timeout=10.0) as video_sock:
                video_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print(f"Streaming H.264 to PICO at {request.ip}:{request.port}")
                frame_count = 0
                last_log = time.monotonic()

                while not self.stop_event.is_set():
                    start = time.monotonic()
                    images = None
                    if self.config.test_pattern:
                        output = _make_test_pattern(width, height, frame_count)
                        for packet in encoder.encode(output):
                            video_sock.sendall(struct.pack(">I", len(packet)) + packet)
                        frame_count += 1
                    elif client is not None:
                        sample = client.read(blocking=False)
                        images = sample.get("images") if sample else None

                    if not self.config.test_pattern and images:
                        if self.config.camera_name == "all":
                            mono_width = width // 2 if effective_stereo_mode == "duplicate" else width
                            image_bgr = _compose_all_cameras(
                                images,
                                width=mono_width,
                                height=height,
                                input_color=self.config.jpeg_input_color,
                            )
                        elif self.config.camera_name in images:
                            image_bgr = _label(
                                _to_bgr(
                                    images[self.config.camera_name],
                                    self.config.jpeg_input_color,
                                ),
                                self.config.camera_name,
                            )
                        else:
                            image_bgr = None

                        if image_bgr is None:
                            time.sleep(period)
                            continue

                        output = _format_output_frame(
                            image_bgr,
                            width,
                            height,
                            effective_stereo_mode,
                        )
                        for packet in encoder.encode(output):
                            video_sock.sendall(struct.pack(">I", len(packet)) + packet)
                        frame_count += 1

                    now = time.monotonic()
                    if now - last_log > 2.0:
                        print(f"Sent {frame_count} frames")
                        last_log = now

                    remaining = period - (time.monotonic() - start)
                    if remaining > 0:
                        time.sleep(remaining)

                for packet in encoder.flush():
                    video_sock.sendall(struct.pack(">I", len(packet)) + packet)
        except Exception as exc:
            print(f"Streaming stopped with error: {exc}")
        finally:
            if client is not None:
                client.close()
            print("Stream thread exited")


def main(config: XRobotoolkitSimVideoSenderConfig) -> None:
    sender = SimVideoSender(config)
    try:
        sender.serve()
    except KeyboardInterrupt:
        print("\nStopping XRoboToolkit sim video sender")
        sender.stop_event.set()
        sender._stop_streaming()


if __name__ == "__main__":
    main(tyro.cli(XRobotoolkitSimVideoSenderConfig))
