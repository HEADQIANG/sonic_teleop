#!/usr/bin/env python3
"""Visualize PN-Link retargeted G1 joint targets in MuJoCo.

This is a passive target-pose viewer. It subscribes to PN-Link ROS2
JointState, maps the 53-joint retarget output into SONIC/G1 29-dim body
joints, optionally applies the same bridge safety/mode filtering, and writes
the resulting q directly into a MuJoCo model for visualization.

It does not run WBC, does not publish motor commands, and does not modify the
robot model.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
from typing import Optional

import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from gear_sonic.scripts.pnlink_ros2_v1_bridge import (  # noqa: E402
    ISAACLAB_ORDER,
    JOINT_LIMITS,
    MODE_SCALES,
    G1IsaacLabMapper,
    SafetyFilter,
)
from gear_sonic.utils.teleop.zmq.zmq_planner_sender import HEADER_SIZE  # noqa: E402

rclpy = None
JointState = None


DEFAULT_DEX1_XML = (
    "gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml"
)
DEFAULT_DEX3_XML = (
    "gear_sonic/data/robot_model/model_data/g1/scene_43dof_atec_task_b_dex3_small.xml"
)


def _ensure_ros2() -> None:
    global rclpy, JointState
    if rclpy is None:
        try:
            import rclpy as _rclpy
            from sensor_msgs.msg import JointState as _JointState

            rclpy = _rclpy
            JointState = _JointState
        except ImportError as e:
            raise ImportError(
                "ROS2 (rclpy + sensor_msgs) is required for --source ros2. "
                "On this machine use Jazzy with /usr/bin/python3 and "
                "PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:."
            ) from e


class LatestJointState:
    """Small ROS2 subscriber holder for the latest PN-Link JointState."""

    def __init__(self, topic: str):
        _ensure_ros2()
        self.node = rclpy.create_node("pnlink_v1_target_viewer")
        self.names: list[str] = []
        self.positions: list[float] = []
        self.arrival_time = 0.0
        self.count = 0
        self.sub = self.node.create_subscription(JointState, topic, self._callback, 10)

    def _callback(self, msg) -> None:
        self.names = list(msg.name)
        self.positions = list(msg.position)
        self.arrival_time = time.time()
        self.count += 1

    @property
    def has_data(self) -> bool:
        return self.count > 0

    def age(self) -> float:
        if not self.has_data:
            return float("inf")
        return time.time() - self.arrival_time


class ZmqV1PoseSubscriber:
    """SUB socket for already-filtered SONIC v1 pose messages."""

    def __init__(self, connect_addr: str, topic: str):
        import zmq

        self.topic = topic.encode("utf-8")
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.SUB)
        self.socket.setsockopt(zmq.CONFLATE, 1)
        self.socket.setsockopt(zmq.SUBSCRIBE, self.topic)
        self.socket.connect(connect_addr)
        self.count = 0
        self.arrival_time = 0.0

    def poll_joint_pos(self) -> Optional[np.ndarray]:
        import zmq

        latest_q = None
        while True:
            try:
                msg = self.socket.recv(flags=zmq.NOBLOCK)
            except zmq.Again:
                break

            latest_q = self._parse_message(msg)
            self.count += 1
            self.arrival_time = time.time()

        return latest_q

    def _parse_message(self, msg: bytes) -> Optional[np.ndarray]:
        if not msg.startswith(self.topic):
            return None

        header_start = len(self.topic)
        header_end = header_start + HEADER_SIZE
        if len(msg) < header_end:
            print("[pnlink-target-viewer] WARNING: short ZMQ message")
            return None

        header = json.loads(msg[header_start:header_end].rstrip(b"\x00").decode("utf-8"))
        payload = memoryview(msg)[header_end:]
        offset = 0
        dtype_map = {
            "f32": np.dtype("<f4"),
            "f64": np.dtype("<f8"),
            "i32": np.dtype("<i4"),
            "i64": np.dtype("<i8"),
        }

        for field in header.get("fields", []):
            name = field["name"]
            dtype = dtype_map.get(field["dtype"])
            shape = tuple(int(x) for x in field["shape"])
            if dtype is None:
                print(f"[pnlink-target-viewer] WARNING: unsupported dtype {field['dtype']}")
                return None

            nbytes = int(np.prod(shape)) * dtype.itemsize
            if offset + nbytes > len(payload):
                print("[pnlink-target-viewer] WARNING: truncated ZMQ payload")
                return None

            if name == "joint_pos":
                arr = np.frombuffer(payload[offset:offset + nbytes], dtype=dtype).reshape(shape)
                if arr.shape[-1] != 29:
                    print(f"[pnlink-target-viewer] WARNING: joint_pos shape {arr.shape}, expected *x29")
                    return None
                return np.asarray(arr[-1], dtype=np.float32)

            offset += nbytes

        print("[pnlink-target-viewer] WARNING: ZMQ message missing joint_pos")
        return None

    def close(self) -> None:
        self.socket.close()
        self.context.term()


class G1MujocoTargetModel:
    """MuJoCo model wrapper that applies 29 IsaacLab-order joint targets by name."""

    def __init__(self, xml_path: str, base_z: float):
        import mujoco
        import mujoco.viewer

        self.mujoco = mujoco
        self.viewer_mod = mujoco.viewer

        path = Path(xml_path)
        if not path.is_absolute():
            path = _REPO_ROOT / path
        self.xml_path = str(path)
        self.model = mujoco.MjModel.from_xml_path(self.xml_path)
        self.data = mujoco.MjData(self.model)

        self._joint_qpos_addr: dict[str, int] = {}
        for name in ISAACLAB_ORDER:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                raise ValueError(f"MuJoCo model is missing required joint: {name}")
            self._joint_qpos_addr[name] = int(self.model.jnt_qposadr[joint_id])

        self._reset_pose(base_z=base_z)
        self.viewer = mujoco.viewer.launch_passive(
            self.model,
            self.data,
            key_callback=self._key_callback,
        )
        if self.viewer is not None:
            self.viewer.cam.azimuth = 120
            self.viewer.cam.elevation = -25
            self.viewer.cam.distance = 2.2
            self.viewer.cam.lookat = np.array([0.0, 0.0, 0.7])

    def _reset_pose(self, base_z: float) -> None:
        self.mujoco.mj_resetData(self.model, self.data)
        # Most G1 scenes use a free root joint at qpos[0:7].
        if self.model.nq >= 7:
            self.data.qpos[0:3] = np.array([0.0, 0.0, base_z], dtype=np.float64)
            self.data.qpos[3:7] = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.mujoco.mj_forward(self.model, self.data)

    def _key_callback(self, key: int) -> None:
        # 82 is GLFW_KEY_R. Keep this tiny so the viewer stays dependency-light.
        if key in (ord("R"), ord("r"), 82):
            self._reset_pose(base_z=float(self.data.qpos[2]) if self.model.nq >= 3 else 0.78)
            print("[pnlink-target-viewer] reset pose")

    def apply_q(self, q_il: np.ndarray) -> None:
        for i, name in enumerate(ISAACLAB_ORDER):
            self.data.qpos[self._joint_qpos_addr[name]] = float(q_il[i])
        self.mujoco.mj_forward(self.model, self.data)

    def sync(self) -> bool:
        if self.viewer is None or not self.viewer.is_running():
            return False
        self.viewer.sync()
        return True

    def close(self) -> None:
        if self.viewer is not None:
            self.viewer.close()


def _clip_raw_q(q: np.ndarray) -> np.ndarray:
    lows = np.array([JOINT_LIMITS[name][0] for name in ISAACLAB_ORDER], dtype=np.float64)
    highs = np.array([JOINT_LIMITS[name][1] for name in ISAACLAB_ORDER], dtype=np.float64)
    return np.clip(q, lows, highs).astype(np.float32)


def _print_status(
    mode: str,
    q: np.ndarray,
    raw_q: np.ndarray,
    sub_count: int,
    pub_count: int,
    start_time: float,
) -> None:
    elapsed = max(time.time() - start_time, 1e-6)
    max_abs = float(np.max(np.abs(raw_q - q)))
    print(
        f"[pnlink-target-viewer] sub={sub_count / elapsed:.1f} Hz "
        f"view={pub_count / elapsed:.1f} Hz mode={mode} "
        f"max_raw_to_view_delta={max_abs:.3f} "
        f"LhipYaw(raw/view)={raw_q[6]:+.3f}/{q[6]:+.3f} "
        f"RhipYaw(raw/view)={raw_q[7]:+.3f}/{q[7]:+.3f}"
    )


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Visualize PN-Link G1 target pose in MuJoCo")
    p.add_argument(
        "--source",
        default="zmq",
        choices=["zmq", "ros2"],
        help="zmq displays bridge output; ros2 displays raw PN-Link JointState",
    )
    p.add_argument("--ros-topic", default="/joint_states", help="PN-Link JointState topic")
    p.add_argument("--connect", default="tcp://localhost:5556", help="ZMQ v1 pose publisher")
    p.add_argument("--topic", default="pose", help="ZMQ topic prefix")
    p.add_argument(
        "--mode",
        default="upper",
        choices=["raw", "upper", "waist_upper", "full_low_gain", "full"],
        help="ROS2 source only: raw shows clamped PN-Link target; other modes match bridge safety scaling",
    )
    p.add_argument(
        "--hand-type",
        default="dex1",
        choices=["dex1", "dex3"],
        help="Which visual G1 hand model to load",
    )
    p.add_argument("--xml", default="", help="Override MuJoCo XML scene path")
    p.add_argument("--base-z", type=float, default=0.78, help="Viewer root height")
    p.add_argument("--view-hz", type=float, default=50.0, help="Viewer update rate")
    p.add_argument("--print-rate", action="store_true", help="Print input/view rates")
    p.add_argument("--print-interval", type=float, default=5.0, help="Rate print interval")
    p.add_argument("--lowpass-alpha", type=float, default=0.35)
    p.add_argument("--max-vel-rad-s", type=float, default=8.0)
    p.add_argument("--max-delta-rad", type=float, default=0.35)
    p.add_argument("--ramp-time", type=float, default=2.0)
    return p


def main() -> int:
    args = build_parser().parse_args()
    if args.view_hz <= 0.0:
        raise SystemExit("--view-hz must be > 0")

    xml_path = args.xml
    if not xml_path:
        xml_path = DEFAULT_DEX1_XML if args.hand_type == "dex1" else DEFAULT_DEX3_XML

    mapper = G1IsaacLabMapper()
    safety: Optional[SafetyFilter] = None
    if args.source == "ros2" and args.mode != "raw":
        safety = SafetyFilter(
            mode=args.mode,
            lowpass_alpha=args.lowpass_alpha,
            max_vel_rad_s=args.max_vel_rad_s,
            max_delta_rad=args.max_delta_rad,
            ramp_time=args.ramp_time,
        )

    ros_source: Optional[LatestJointState] = None
    zmq_source: Optional[ZmqV1PoseSubscriber] = None
    if args.source == "ros2":
        _ensure_ros2()
        rclpy.init(args=None)
        ros_source = LatestJointState(args.ros_topic)
    else:
        zmq_source = ZmqV1PoseSubscriber(connect_addr=args.connect, topic=args.topic)

    target_model = G1MujocoTargetModel(xml_path=xml_path, base_z=args.base_z)

    print("=" * 70)
    print("PN-Link G1 Target Viewer")
    print("=" * 70)
    print(f"  Source:    {args.source}")
    if args.source == "ros2":
        print(f"  ROS topic: {args.ros_topic}")
    else:
        print(f"  ZMQ:       {args.connect}, topic={args.topic}")
    print(f"  XML:       {target_model.xml_path}")
    print(f"  Mode:      {args.mode}")
    if args.source == "ros2" and args.mode != "raw":
        print(f"  Scales:    {MODE_SCALES[args.mode]}")
    if args.source == "zmq":
        print("  Note:      mode is determined by the running PN-Link bridge")
    print("  Keys:      R reset viewer pose, close window or Ctrl+C to exit")
    print("=" * 70)

    last_q: Optional[np.ndarray] = None
    prev_time: Optional[float] = None
    start_time = time.time()
    report_start = start_time
    last_report = start_time
    last_sub_count = 0
    view_count = 0

    try:
        while True:
            if args.source == "ros2":
                assert ros_source is not None
                if not rclpy.ok():
                    break
                rclpy.spin_once(ros_source.node, timeout_sec=0.0)

                if ros_source.has_data:
                    raw_q = mapper.extract(ros_source.names, ros_source.positions)
                else:
                    raw_q = None

                if raw_q is not None:
                    now = time.time()
                    dt = 0.0 if prev_time is None else now - prev_time
                    prev_time = now

                    if args.mode == "raw":
                        q = _clip_raw_q(raw_q)
                    else:
                        assert safety is not None
                        q = safety.process(raw_q, dt)
                        if q is None:
                            q = last_q

                    if q is not None:
                        target_model.apply_q(q)
                        last_q = q.copy()
                        view_count += 1

                    if args.print_rate and now - last_report >= args.print_interval and last_q is not None:
                        _print_status(
                            args.mode,
                            last_q,
                            raw_q,
                            ros_source.count - last_sub_count,
                            view_count,
                            report_start,
                        )
                        report_start = now
                        last_report = now
                        last_sub_count = ros_source.count
                        view_count = 0
            else:
                assert zmq_source is not None
                q = zmq_source.poll_joint_pos()
                if q is not None:
                    target_model.apply_q(q)
                    last_q = q.copy()
                    view_count += 1

                now = time.time()
                if args.print_rate and now - last_report >= args.print_interval and last_q is not None:
                    _print_status(
                        "zmq",
                        last_q,
                        last_q,
                        zmq_source.count - last_sub_count,
                        view_count,
                        report_start,
                    )
                    report_start = now
                    last_report = now
                    last_sub_count = zmq_source.count
                    view_count = 0

            if not target_model.sync():
                break
            time.sleep(1.0 / args.view_hz)
    except KeyboardInterrupt:
        print("\n[pnlink-target-viewer] Keyboard interrupt.")
    finally:
        target_model.close()
        if ros_source is not None:
            ros_source.node.destroy_node()
            rclpy.shutdown()
        if zmq_source is not None:
            zmq_source.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
