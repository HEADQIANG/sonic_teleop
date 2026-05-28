#!/usr/bin/env python3
"""
PN-Link MCP Bridge → SONIC ZMQ v3.

Reads MCPAvatar joints from PN-Link SDK, builds parent tree,
computes forward kinematics, maps to 24-point SMPL-like format,
generates ZMQ v3 fields, and publishes to SONIC deployment.

Usage:
    python gear_sonic/scripts/pnlink_zmq_bridge.py --dry-run --print-joints
    python gear_sonic/scripts/pnlink_zmq_bridge.py --self-test-zmq
    python gear_sonic/scripts/pnlink_zmq_bridge.py --publish-mock

References:
    PN-Link SDK: mocapapi_python/
    PICO v3 reference: gear_sonic/scripts/pico_manager_thread_server.py
    ZMQ v3 protocol: docs/source/tutorials/zmq.md
"""

import argparse
import json
import os
import sys
import time
from typing import Optional

import numpy as np
from scipy.spatial.transform import Rotation as sRot

# Ensure repo root is on sys.path so gear_sonic is importable
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

# PN-Link SDK path (derived from repo root, sibling to sonic_teleop)
_PNLINK_SDK_DIR = os.path.join(os.path.dirname(_REPO_ROOT), "PNlink_mocap", "mocapapi_python")
if os.path.isdir(_PNLINK_SDK_DIR):
    sys.path.insert(0, _PNLINK_SDK_DIR)

try:
    from mocap_main_base import MCPBase
    from mocap_api import (
        MCPAvatar,
        MCPBvhData,
        MCPBvhDisplacement,
        MCPBvhRotation,
        MCPJointTag,
        MCPEventType,
        EMCPCommand,
        MCPReplay,
    )

    _PNLINK_AVAILABLE = True
except ImportError as e:
    _PNLINK_AVAILABLE = False
    _PNLINK_IMPORT_ERROR = str(e)

from gear_sonic.utils.teleop.zmq.zmq_planner_sender import pack_pose_message

# Optional PICO SMPL helpers (same path as pico_manager_thread_server.py).
try:
    import torch
    from gear_sonic.trl.utils.torch_transform import (
        angle_axis_to_quaternion,
        compute_human_joints,
        quat_apply,
        quat_inv,
        quaternion_to_angle_axis,
    )
    from gear_sonic.isaac_utils.rotations import (
        remove_smpl_base_rot as _REMOVE_SMPL_BASE_ROT,
        smpl_root_ytoz_up as _SMPL_ROOT_YTOZ_UP,
    )

    _SMPL_HELPERS_AVAILABLE = True
except ImportError as e:
    torch = None
    angle_axis_to_quaternion = None
    compute_human_joints = None
    quat_apply = None
    quat_inv = None
    quaternion_to_angle_axis = None
    _REMOVE_SMPL_BASE_ROT = None
    _SMPL_ROOT_YTOZ_UP = None
    _SMPL_HELPERS_AVAILABLE = False
    _SMPL_HELPER_IMPORT_ERROR = str(e)

# ---------------------------------------------------------------------------
# Constants: PN-Link joint names by tag (MCPJointTag enum, 0..60)
# ---------------------------------------------------------------------------
JOINT_TAG_NAMES = [
    "Hips",
    "RightUpLeg",
    "RightLeg",
    "RightFoot",
    "LeftUpLeg",
    "LeftLeg",
    "LeftFoot",
    "Spine",
    "Spine1",
    "Spine2",
    "Neck",
    "Neck1",
    "Head",
    "RightShoulder",
    "RightArm",
    "RightForeArm",
    "RightHand",
    "RightHandThumb1",
    "RightHandThumb2",
    "RightHandThumb3",
    "RightInHandIndex",
    "RightHandIndex1",
    "RightHandIndex2",
    "RightHandIndex3",
    "RightInHandMiddle",
    "RightHandMiddle1",
    "RightHandMiddle2",
    "RightHandMiddle3",
    "RightInHandRing",
    "RightHandRing1",
    "RightHandRing2",
    "RightHandRing3",
    "RightInHandPinky",
    "RightHandPinky1",
    "RightHandPinky2",
    "RightHandPinky3",
    "LeftShoulder",
    "LeftArm",
    "LeftForeArm",
    "LeftHand",
    "LeftHandThumb1",
    "LeftHandThumb2",
    "LeftHandThumb3",
    "LeftInHandIndex",
    "LeftHandIndex1",
    "LeftHandIndex2",
    "LeftHandIndex3",
    "LeftInHandMiddle",
    "LeftHandMiddle1",
    "LeftHandMiddle2",
    "LeftHandMiddle3",
    "LeftInHandRing",
    "LeftHandRing1",
    "LeftHandRing2",
    "LeftHandRing3",
    "LeftInHandPinky",
    "LeftHandPinky1",
    "LeftHandPinky2",
    "LeftHandPinky3",
    "Spine3",
]

# ---------------------------------------------------------------------------
# Fallback parent tree (from mocap_main_stickman_ros2.py)
# ---------------------------------------------------------------------------
FALLBACK_PARENT_TREE = {
    "Hips": None,
    "RightUpLeg": "Hips",
    "RightLeg": "RightUpLeg",
    "RightFoot": "RightLeg",
    "LeftUpLeg": "Hips",
    "LeftLeg": "LeftUpLeg",
    "LeftFoot": "LeftLeg",
    "Spine": "Hips",
    "Spine1": "Spine",
    "Spine2": "Spine1",
    "Neck": "Spine2",
    "Neck1": "Neck",
    "Head": "Neck1",
    "RightShoulder": "Spine2",
    "RightArm": "RightShoulder",
    "RightForeArm": "RightArm",
    "RightHand": "RightForeArm",
    "LeftShoulder": "Spine2",
    "LeftArm": "LeftShoulder",
    "LeftForeArm": "LeftArm",
    "LeftHand": "LeftForeArm",
}

# ---------------------------------------------------------------------------
# SONIC 24-point parent indices (from pico_manager_thread_server.py)
# ---------------------------------------------------------------------------
SONIC_PARENT_INDICES = [
    -1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9,
    12, 13, 14, 16, 17, 18, 19, 20, 22,
][:24]

SONIC_JOINT_NAMES = [
    "root", "left_hip", "right_hip", "spine",
    "left_knee", "right_knee", "spine1",
    "left_ankle", "right_ankle", "spine2",
    "left_foot", "right_foot", "neck",
    "left_collar", "right_collar", "head",
    "left_shoulder", "right_shoulder",
    "left_elbow", "right_elbow",
    "left_wrist", "right_wrist",
    "left_hand", "right_hand",
]

# ---------------------------------------------------------------------------
# Module 1: PNLinkSkeletonBuilder
# ---------------------------------------------------------------------------
class PNLinkSkeletonBuilder:
    """Build and maintain the PN-Link parent tree from SDK joint data."""

    def __init__(self):
        self.parent_map: dict[str, Optional[str]] = {}
        self.child_map: dict[str, list[str]] = {}
        self.joint_names: list[str] = []
        self._built = False

    def build(self, joints: list) -> None:
        self.joint_names = []
        joint_objs: dict[str, object] = {}

        for joint in joints:
            name = joint.get_name()
            self.joint_names.append(name)
            joint_objs[name] = joint

        # Try SDK parent tag first
        sdk_parent_map: dict[str, Optional[str]] = {}
        sdk_ok = True
        for name in self.joint_names:
            joint = joint_objs[name]
            try:
                parent_tag = joint.get_parent_joint_tag(joint.get_tag())
            except RuntimeError:
                sdk_ok = False
                break
            if parent_tag < 0 or parent_tag >= len(JOINT_TAG_NAMES):
                sdk_parent_map[name] = None
            else:
                parent_name = JOINT_TAG_NAMES[parent_tag]
                sdk_parent_map[name] = None if parent_name == name else parent_name

        if sdk_ok and any(p is not None for p in sdk_parent_map.values()):
            self.parent_map = sdk_parent_map
        else:
            self.parent_map = {
                name: FALLBACK_PARENT_TREE.get(name)
                for name in self.joint_names
            }

        # Build child map
        self.child_map = {name: [] for name in self.joint_names}
        for name, parent in self.parent_map.items():
            if parent and parent in self.child_map:
                self.child_map[parent].append(name)

        self._built = True

    def get_root_name(self) -> Optional[str]:
        if not self._built:
            return None
        for name, parent in self.parent_map.items():
            if parent is None:
                return name
        return self.joint_names[0] if self.joint_names else None

    def print_report(self) -> None:
        print("=" * 70)
        print("PN-Link Joint Tree Report")
        print("=" * 70)
        if not self._built:
            print("(tree not built)")
            return
        root = self.get_root_name()
        print(f"Root joint: {root}")
        print(f"{'Joint':<25} {'Parent':<25} {'Children'}")
        print("-" * 70)
        for name in self.joint_names:
            parent = self.parent_map.get(name, "?")
            children = ", ".join(self.child_map.get(name, []))
            p_str = parent if parent else "(root)"
            print(f"{name:<25} {p_str:<25} {children}")
        print("=" * 70)


# ---------------------------------------------------------------------------
# Module 2: PNLinkForwardKinematics
# ---------------------------------------------------------------------------
class PNLinkForwardKinematics:
    """Forward kinematics: local → global positions and rotations.

    PN-Link SDK provides local position (cm) and local rotation (w,x,y,z).
    This module computes global pose in the PN-Link coordinate frame
    and optionally applies axis reordering for the robot frame.
    """

    def __init__(self, skeleton: PNLinkSkeletonBuilder, unit_scale: float = 0.01):
        self.skeleton = skeleton
        self.unit_scale = unit_scale

    def compute(
        self,
        local_positions: dict[str, tuple[float, float, float]],
        local_rotations: dict[str, tuple[float, float, float, float]],
    ) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray]]:
        """FK: local → global in PN-Link frame (Y-up). Positions in meters."""
        global_positions: dict[str, np.ndarray] = {}
        global_rotations: dict[str, np.ndarray] = {}

        root = self.skeleton.get_root_name()
        if root is None:
            return global_positions, global_rotations

        # BFS from root
        queue = [root]
        while queue:
            name = queue.pop(0)
            parent = self.skeleton.parent_map.get(name)
            local_pos = np.array(local_positions.get(name, (0, 0, 0)), dtype=np.float64)
            local_rot_wxyz = np.array(local_rotations.get(name, (1, 0, 0, 0)), dtype=np.float64)

            if parent is None:
                # Root: global = local (with unit scaling)
                global_positions[name] = local_pos * self.unit_scale
                global_rotations[name] = local_rot_wxyz
            else:
                parent_pos = global_positions[parent]
                parent_rot_wxyz = global_rotations[parent]

                # scipy expects (x, y, z, w), convert from (w, x, y, z)
                p_rot = sRot.from_quat([
                    parent_rot_wxyz[1], parent_rot_wxyz[2],
                    parent_rot_wxyz[3], parent_rot_wxyz[0],
                ])
                l_rot = sRot.from_quat([
                    local_rot_wxyz[1], local_rot_wxyz[2],
                    local_rot_wxyz[3], local_rot_wxyz[0],
                ])

                # Global rotation = parent_rot * local_rot
                g_rot = p_rot * l_rot
                gq = g_rot.as_quat()  # (x, y, z, w)
                global_rot_wxyz = np.array([gq[3], gq[0], gq[1], gq[2]])

                global_rotations[name] = global_rot_wxyz

                # Global position = parent_pos + parent_rot * (local_pos * scale)
                local_scaled = local_pos * self.unit_scale
                global_positions[name] = parent_pos + p_rot.apply(local_scaled)

            for child in self.skeleton.child_map.get(name, []):
                queue.append(child)

        return global_positions, global_rotations


def apply_axis_transform(
    global_positions: dict[str, np.ndarray],
    global_rotations: dict[str, np.ndarray],
    axis_perm: tuple[int, int, int] = (2, 0, 1),
    axis_sign: tuple[int, int, int] = (1, 1, 1),
) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray]]:
    """Apply axis permutation and sign to global positions and rotations.

    Default (2,0,1) maps PN-Link (x,y,z) → robot (z,x,y),
    matching the ROS2 example: robot_xyz = (pn_z, pn_x, pn_y).

    For quaternions, the corresponding rotation matrix is permuted.
    """
    perm = np.array(axis_perm)
    sign = np.array(axis_sign)

    out_pos = {}
    out_rot = {}

    # Permutation matrix for positions
    P = np.zeros((3, 3))
    for i, (p, s) in enumerate(zip(perm, axis_sign)):
        P[i, p] = s

    for name in global_positions:
        pos = global_positions[name]
        out_pos[name] = P @ pos

        rot_wxyz = global_rotations.get(name, np.array([1, 0, 0, 0]))
        rot_scipy = sRot.from_quat([rot_wxyz[1], rot_wxyz[2], rot_wxyz[3], rot_wxyz[0]])
        R = rot_scipy.as_matrix()
        # Permute the rotation matrix: R' = P @ R @ P^T
        R_perm = P @ R @ P.T
        rot_perm = sRot.from_matrix(R_perm)
        q = rot_perm.as_quat()  # (x, y, z, w)
        out_rot[name] = np.array([q[3], q[0], q[1], q[2]])

    return out_pos, out_rot


# ---------------------------------------------------------------------------
# Module 3: PNLinkToSmplLikeMapper
# ---------------------------------------------------------------------------
class PNLinkToSmplLikeMapper:
    """Map PN-Link skeleton to SONIC 24-point SMPL-like body_poses_np."""

    # PN-Link joint name → SONIC index (0-23)
    PN_TO_SONIC = {
        "Hips": 0,
        "LeftUpLeg": 1,
        "RightUpLeg": 2,
        "Spine": 3,
        "LeftLeg": 4,
        "RightLeg": 5,
        "Spine1": 6,
        "LeftFoot": 7,
        "RightFoot": 8,
        "Spine2": 9,
        "Neck": 12,
        "Head": 15,
        "LeftShoulder": 16,
        "RightShoulder": 17,
        "LeftArm": 18,
        "RightArm": 19,
        "LeftForeArm": 20,
        "RightForeArm": 21,
        "LeftHand": 22,
        "RightHand": 23,
    }

    def __init__(self):
        self._estimated: list[int] = []

    def map(
        self,
        global_positions: dict[str, np.ndarray],
        global_rotations: dict[str, np.ndarray],
        unit_scale: float = 0.01,
    ) -> np.ndarray:
        """Produce (24, 7) body_poses_np.

        Each row: [x, y, z, qx, qy, qz, qw] (scalar-last quaternion).
        """
        body = np.zeros((24, 7), dtype=np.float32)
        self._estimated = []

        # Direct mappings
        for pn_name, sonic_idx in self.PN_TO_SONIC.items():
            if pn_name in global_positions:
                pos = global_positions[pn_name]
                rot_wxyz = global_rotations.get(pn_name, np.array([1, 0, 0, 0]))
                body[sonic_idx, :3] = pos.astype(np.float32)
                # (w,x,y,z) → (qx, qy, qz, qw) for body_poses_np
                body[sonic_idx, 3] = rot_wxyz[1]  # qx
                body[sonic_idx, 4] = rot_wxyz[2]  # qy
                body[sonic_idx, 5] = rot_wxyz[3]  # qz
                body[sonic_idx, 6] = rot_wxyz[0]  # qw

        # Estimated: left_foot (10) from LeftFoot + forward offset
        if "LeftFoot" in global_positions:
            body[10, :3] = self._estimate_toe(
                global_positions["LeftFoot"],
                global_rotations.get("LeftFoot", np.array([1, 0, 0, 0])),
                offset=0.1,
            )
            body[10, 3:] = body[7, 3:]  # same orientation as left_ankle
            self._estimated.append(10)
        else:
            body[10] = body[7]

        # Estimated: right_foot (11)
        if "RightFoot" in global_positions:
            body[11, :3] = self._estimate_toe(
                global_positions["RightFoot"],
                global_rotations.get("RightFoot", np.array([1, 0, 0, 0])),
                offset=0.1,
            )
            body[11, 3:] = body[8, 3:]
            self._estimated.append(11)
        else:
            body[11] = body[8]

        # Estimated: left_collar (13) = LeftShoulder
        if "LeftShoulder" in global_positions:
            body[13] = body[16]
            self._estimated.append(13)

        # Estimated: right_collar (14) = RightShoulder
        if "RightShoulder" in global_positions:
            body[14] = body[17]
            self._estimated.append(14)

        return body

    @staticmethod
    def _estimate_toe(
        foot_pos: np.ndarray,
        foot_rot_wxyz: np.ndarray,
        offset: float = 0.1,
    ) -> np.ndarray:
        """Estimate toe position by offsetting foot along its local Z."""
        rot = sRot.from_quat([foot_rot_wxyz[1], foot_rot_wxyz[2], foot_rot_wxyz[3], foot_rot_wxyz[0]])
        return (foot_pos + rot.apply(np.array([0.0, 0.0, offset]))).astype(np.float32)

    def print_report(self) -> None:
        print("=" * 70)
        print("SMPL 24-Point Mapping Report")
        print("=" * 70)
        for idx in range(24):
            name = SONIC_JOINT_NAMES[idx] if idx < len(SONIC_JOINT_NAMES) else "?"
            pn_src = [pn for pn, si in self.PN_TO_SONIC.items() if si == idx]
            if pn_src:
                src = pn_src[0]
            elif idx in (10, 11):
                side = "left" if idx == 10 else "right"
                src = f"estimated ({side}_ankle + toe)"
            elif idx in (13, 14):
                side = "left" if idx == 13 else "right"
                src = f"estimated (copy of {side}_shoulder)"
            else:
                src = "UNMAPPED"
            tag = "  [E]" if idx in self._estimated else ""
            print(f"  {idx:2d} {name:<20} ← {src}{tag}")
        print("=" * 70)


# ---------------------------------------------------------------------------
# Module 4: SonicV3PoseBuilder
# ---------------------------------------------------------------------------
class SonicV3PoseBuilder:
    """Build ZMQ v3 fields from 24-point body_poses_np.

    Produces smpl_pose, smpl_joints, body_quat_w, joint_pos, joint_vel,
    frame_index per ZMQ v3 protocol.

    Legacy PN-Link path used before the 8.1 lower-body experiment:

      1. smpl_joints = body_poses_np positions directly
      2. body_quat_w = root quaternion converted back to wxyz
      3. smpl_pose = local axis-angle from global quaternions
    """

    def __init__(self, num_frames: int = 5, allow_root_local_fallback: bool = False):
        self.num_frames = num_frames
        self._frame_index = 0
        self.allow_root_local_fallback = allow_root_local_fallback
        self._warned_smpl_helper_fallback = False
        self.last_smpl_source = "unknown"

    def _warn_smpl_helper_fallback(self, reason: str) -> None:
        if self._warned_smpl_helper_fallback:
            return
        print(
            "[SonicV3PoseBuilder] WARNING: falling back to PN-Link root-local "
            f"smpl_joints because PICO SMPL helper is unavailable: {reason}"
        )
        self._warned_smpl_helper_fallback = True

    def _compute_with_pico_smpl_helper(self, local_aa: np.ndarray) -> Optional[dict[str, np.ndarray]]:
        """Run the same local-pose -> SMPL-joints path used by PICO."""
        if not _SMPL_HELPERS_AVAILABLE:
            self._warn_smpl_helper_fallback(
                globals().get("_SMPL_HELPER_IMPORT_ERROR", "import failed")
            )
            return None

        try:
            with torch.no_grad():
                body_pose = torch.from_numpy(local_aa[1:].reshape(1, -1)).float()
                global_orient = torch.from_numpy(local_aa[0].reshape(1, 3)).float()

                global_orient_quat = angle_axis_to_quaternion(global_orient)
                if _SMPL_ROOT_YTOZ_UP is not None:
                    global_orient_quat = _SMPL_ROOT_YTOZ_UP(global_orient_quat)
                global_orient_new = quaternion_to_angle_axis(global_orient_quat)

                joints = compute_human_joints(
                    body_pose=body_pose[..., :63],
                    global_orient=global_orient_new,
                )

                if _REMOVE_SMPL_BASE_ROT is not None:
                    global_orient_quat = _REMOVE_SMPL_BASE_ROT(
                        global_orient_quat, w_last=False
                    )

                global_orient_quat_inv = (
                    quat_inv(global_orient_quat)
                    .unsqueeze(1)
                    .repeat(1, joints.shape[1], 1)
                )
                smpl_joints_local = quat_apply(global_orient_quat_inv, joints)

            return {
                "smpl_pose": (
                    body_pose.detach().cpu().numpy()[:, :63].reshape(1, 21, 3)
                ).astype(np.float32),
                "smpl_joints": (
                    smpl_joints_local.detach().cpu().numpy().reshape(1, 24, 3)
                ).astype(np.float32),
                "body_quat_w": (
                    global_orient_quat.detach().cpu().numpy().reshape(1, 4)
                ).astype(np.float32),
            }
        except Exception as e:
            self._warn_smpl_helper_fallback(str(e))
            return None

    def compute(self, body_poses_np: np.ndarray) -> dict:
        """Convert body_poses_np (24,7) to v3 fields with N=batch frames."""
        positions = body_poses_np[:, :3].copy()  # (24, 3)
        # body_poses_np quat is [qx, qy, qz, qw]; convert to [qw, qx, qy, qz]
        global_quats_wxyz = body_poses_np[:, [6, 3, 4, 5]]

        # Replace zero-norm quaternions with identity quaternion
        norms = np.linalg.norm(global_quats_wxyz, axis=1)
        identity_q = np.array([1.0, 0.0, 0.0, 0.0])
        for i in range(len(norms)):
            if norms[i] < 1e-6:
                global_quats_wxyz[i] = identity_q

        global_rots = sRot.from_quat(global_quats_wxyz, scalar_first=True)

        # Compute local axis-angle from global rotations.
        local_aa = np.empty((24, 3), dtype=np.float64)
        for i in range(24):
            if SONIC_PARENT_INDICES[i] == -1:
                local_aa[i] = global_rots[i].as_rotvec()
            else:
                local_aa[i] = (global_rots[SONIC_PARENT_INDICES[i]].inv()
                               * global_rots[i]).as_rotvec()

        smpl_pose = local_aa[1:22].reshape(1, 21, 3).astype(np.float32)
        smpl_joints = positions.reshape(1, 24, 3).astype(np.float32)
        body_quat_w = global_quats_wxyz[0].reshape(1, 4).astype(np.float32)
        self.last_smpl_source = "pnlink_legacy_global"

        joint_pos = np.zeros((1, 29), dtype=np.float32)

        N = self.num_frames
        data = {
            "smpl_pose": np.tile(smpl_pose, (N, 1, 1)).astype(np.float32),
            "smpl_joints": np.tile(smpl_joints, (N, 1, 1)).astype(np.float32),
            "body_quat_w": np.tile(body_quat_w, (N, 1)).astype(np.float32),
            "joint_pos": np.tile(joint_pos, (N, 1)).astype(np.float32),
            "joint_vel": np.zeros((N, 29), dtype=np.float32),
            "frame_index": np.arange(
                self._frame_index, self._frame_index + N, dtype=np.int64
            ),
        }
        self._frame_index += N
        return data

    def compute_single(self, body_poses_np: np.ndarray) -> dict:
        """Single-frame variant (N=1)."""
        self.num_frames = 1
        return self.compute(body_poses_np)


# ---------------------------------------------------------------------------
# Module 5: ZmqPosePublisher
# ---------------------------------------------------------------------------
class ZmqPosePublisher:
    """ZMQ PUB socket for v3 pose messages."""

    def __init__(self, bind_addr: str = "tcp://*:5556", topic: str = "pose"):
        import zmq

        self.bind_addr = bind_addr
        self.topic = topic
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.PUB)
        self.socket.setsockopt(zmq.LINGER, 500)
        self.socket.bind(bind_addr)
        print(f"ZMQ PUB bound to {bind_addr}, topic='{topic}'")

    def publish(self, v3_data: dict) -> None:
        msg = pack_pose_message(v3_data, topic=self.topic, version=3)
        self.socket.send(msg)

    def close(self) -> None:
        try:
            self.socket.close()
        except Exception:
            pass
        try:
            self.context.term()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Module 6: PNLinkMCPBridge
# ---------------------------------------------------------------------------
class PNLinkMCPBridge(MCPBase):
    """Bridge: PN-Link SDK event loop → SONIC ZMQ v3."""

    def __init__(self, args: argparse.Namespace):
        # Apply PN-Link network config from env/args before base init
        if args.pnlink_local_ip:
            os.environ["PNLINK_LOCAL_IP"] = args.pnlink_local_ip
        if args.pnlink_server_ip:
            os.environ["PNLINK_SERVER_IP"] = args.pnlink_server_ip

        super().__init__()

        self.args = args
        self.dry_run = args.dry_run
        self.target_fps = args.target_fps
        self.num_frames = args.num_frames_to_send
        self.unit_scale = args.unit_scale
        self.axis_perm = tuple(args.axis_map)
        self.axis_sign = tuple(args.axis_sign)
        self.print_rate = args.print_rate
        self.record_dir = args.record_dir
        self.debug_pose = args.debug_pose
        self.debug_pose_interval = max(1, args.debug_pose_interval)

        # Sub-modules
        self.skeleton = PNLinkSkeletonBuilder()
        self.mapper = PNLinkToSmplLikeMapper()
        self.sonic_builder = SonicV3PoseBuilder(
            num_frames=self.num_frames,
            allow_root_local_fallback=args.allow_root_local_smpl_fallback,
        )

        self._publisher: Optional[ZmqPosePublisher] = None
        if not self.dry_run:
            self._publisher = ZmqPosePublisher(
                bind_addr=args.zmq_bind, topic=args.topic
            )

        # Stats
        self._frame_count = 0
        self._total_frame_count = 0
        self._last_print = time.time()
        self._print_interval = 5.0
        self._captured = False

        if self.record_dir:
            os.makedirs(self.record_dir, exist_ok=True)

    # -- MCPBase event override ------------------------------------------------

    def handleAvatar(self, avatar_handle):
        try:
            avatar = MCPAvatar(avatar_handle)
            joints = avatar.get_joints()

            # Build skeleton once
            if not self.skeleton._built:
                self.skeleton.build(joints)
                if self.args.print_joints:
                    self.skeleton.print_report()
                # Rebuild mapper with new skeleton for report
                if self.args.print_joints:
                    print("\n--- First frame joint data ---")
                    for j in joints:
                        name = j.get_name()
                        tag = j.get_tag()
                        pos = j.get_local_position()
                        rot = j.get_local_rotation()
                        parent_tag = j.get_parent_joint_tag(tag)
                        parent_name = (JOINT_TAG_NAMES[parent_tag]
                                       if 0 <= parent_tag < len(JOINT_TAG_NAMES)
                                       else "?")
                        print(f"  {name:<20} tag={tag:2d}  parent={parent_name:<20}  "
                              f"pos={pos}  rot={rot}")

            # Read local pose
            local_pos = {}
            local_rot = {}
            for joint in joints:
                name = joint.get_name()
                p = joint.get_local_position()
                r = joint.get_local_rotation()
                if p is None:
                    continue
                local_pos[name] = p
                local_rot[name] = r

            # Validate
            for name in local_pos:
                for v in list(local_pos[name]) + list(local_rot[name]):
                    if np.isnan(v) or np.isinf(v):
                        print(f"[Bridge] WARNING: {name} has NaN/Inf — drop frame")
                        return

            # FK: local → global (PN-Link frame)
            glob_pos, glob_rot = PNLinkForwardKinematics(
                self.skeleton, unit_scale=self.unit_scale
            ).compute(local_pos, local_rot)

            # Axis transform: PN-Link frame → robot frame
            glob_pos, glob_rot = apply_axis_transform(
                glob_pos, glob_rot,
                axis_perm=self.axis_perm,
                axis_sign=self.axis_sign,
            )

            # Map to 24-point SMPL-like
            body_poses = self.mapper.map(glob_pos, glob_rot)

            # Build v3 fields and publish
            v3 = self.sonic_builder.compute(body_poses)

            if self.args.validate_smpl:
                self._print_smpl_validation(body_poses, v3, glob_pos)

            if (self.debug_pose and
                    self._total_frame_count % self.debug_pose_interval == 0):
                self._print_debug(glob_pos, glob_rot)

            if not self.dry_run and self._publisher is not None:
                self._publisher.publish(v3)

            if self.record_dir:
                out = os.path.join(
                    self.record_dir, f"frame_{self._frame_count:06d}.npz"
                )
                np.savez_compressed(out, body_poses_np=body_poses, **v3)

            self._frame_count += 1
            self._total_frame_count += 1
            self._maybe_report()

        except Exception as e:
            print(f"[Bridge] handleAvatar error: {e}")
            import traceback
            traceback.print_exc()

    # -- Helpers ---------------------------------------------------------------

    # -- Validation helpers ---------------------------------------------------

    def _print_smpl_validation(self, body_poses, v3, glob_pos):
        print("=" * 70)
        print(f"--- SMPL Validation Frame {self._frame_count} ---")
        print("=" * 70)

        # body_poses_np
        print(f"body_poses_np shape: {body_poses.shape}")
        assert body_poses.shape == (24, 7), f"Expected (24,7), got {body_poses.shape}"
        bp_nan = np.any(np.isnan(body_poses))
        bp_inf = np.any(np.isinf(body_poses))
        print(f"  NaN: {bp_nan}  Inf: {bp_inf}")
        print(f"smpl_joints source: {self.sonic_builder.last_smpl_source}")

        # v3 fields
        for field in ["smpl_pose", "smpl_joints", "body_quat_w", "joint_pos", "joint_vel", "frame_index"]:
            arr = v3[field]
            nan = np.any(np.isnan(arr)) if arr.dtype.kind != "i" else False
            inf = np.any(np.isinf(arr)) if arr.dtype.kind != "i" else False
            print(f"  {field:<15} shape={str(arr.shape):<20} dtype={str(arr.dtype):<10}"
                  f"  NaN={nan}  Inf={inf}")

        # Direction check (robot frame after axis transform)
        if "LeftHand" in glob_pos and "RightHand" in glob_pos:
            lh = body_poses[22, :3] if body_poses.shape[0] > 22 else None
            rh = body_poses[23, :3] if body_poses.shape[0] > 23 else None
            if lh is not None and rh is not None:
                print(f"  LeftHand  pos=({lh[0]:.4f}, {lh[1]:.4f}, {lh[2]:.4f})")
                print(f"  RightHand pos=({rh[0]:.4f}, {rh[1]:.4f}, {rh[2]:.4f})")
        if "LeftFoot" in glob_pos and "RightFoot" in glob_pos:
            lf = body_poses[7, :3]
            rf = body_poses[8, :3]
            print(f"  LeftFoot  pos=({lf[0]:.4f}, {lf[1]:.4f}, {lf[2]:.4f})")
            print(f"  RightFoot pos=({rf[0]:.4f}, {rf[1]:.4f}, {rf[2]:.4f})")

        print("=" * 70)

    def _print_debug(self, glob_pos, glob_rot):
        keys = ["Hips", "Neck", "LeftHand", "RightHand",
                "LeftFoot", "RightFoot", "Head", "LeftForeArm", "RightForeArm"]
        print(f"--- Frame {self._total_frame_count} ---")
        for k in keys:
            if k in glob_pos:
                p = glob_pos[k]
                r = glob_rot.get(k, [1, 0, 0, 0])
                print(f"  {k:<15} pos=({p[0]:.4f},{p[1]:.4f},{p[2]:.4f})  "
                      f"rot=({r[0]:.3f},{r[1]:.3f},{r[2]:.3f},{r[3]:.3f})")

    def _maybe_report(self):
        if not self.print_rate:
            return
        now = time.time()
        if now - self._last_print >= self._print_interval:
            fps = self._frame_count / (now - self._last_print)
            print(f"[Bridge] Frames: {self._frame_count}, Avg FPS: {fps:.1f}")
            self._frame_count = 0
            self._last_print = now

    def main(self):
        """Start the PN-Link event loop (matches MCPMain pattern)."""
        import asyncio
        try:
            asyncio.run(self.main_async())
        except KeyboardInterrupt:
            print("\nKeyboard interrupt, exiting.")

    async def update(self):
        """Override MCPBase.update with faster poll interval (~1ms)."""
        import asyncio
        try:
            while True:
                evts = self.app.poll_next_event()
                for evt in evts:
                    self.connent_key = True
                    if evt.event_type == MCPEventType.AvatarUpdated:
                        if (self.current_command != EMCPCommand.CommandCalibrateMotion and
                            (self.current_command == -1 or
                             self.current_command == EMCPCommand.CommandStartCapture)):
                            self.capture_key = True
                            self.handleAvatar(evt.event_data.avatar_handle)
                    elif evt.event_type == MCPEventType.Notify:
                        self.handleNotify(evt.event_data.notifyData)
                    elif evt.event_type == MCPEventType.CommandReply:
                        if evt.event_data.commandRespond._replay == MCPReplay.MCPReplay_Response:
                            print('MCPReplay_Response')
                        elif evt.event_data.commandRespond._replay == MCPReplay.MCPReplay_Running:
                            self.handleRunning(evt.event_data.commandRespond)
                        elif evt.event_data.commandRespond._replay == MCPReplay.MCPReplay_Result:
                            self.handleResult(evt.event_data.commandRespond)
                    elif evt.event_type == MCPEventType.RigidBodyUpdated:
                        print('rigid body updated')
                await asyncio.sleep(0.001)
        except asyncio.CancelledError:
            pass
        except Exception as e:
            print(f"An error occurred: {e}")

    def cleanup(self):
        if self._publisher is not None:
            self._publisher.close()
        super().cleanup()


# ---------------------------------------------------------------------------
# Self-test: ZMQ v3 pack
# ---------------------------------------------------------------------------
def run_self_test_zmq():
    print("ZMQ v3 self-test ...")

    data = {
        "smpl_pose": np.zeros((5, 21, 3), dtype=np.float32),
        "smpl_joints": np.zeros((5, 24, 3), dtype=np.float32),
        "body_quat_w": np.zeros((5, 4), dtype=np.float32),
        "joint_pos": np.zeros((5, 29), dtype=np.float32),
        "joint_vel": np.zeros((5, 29), dtype=np.float32),
        "frame_index": np.arange(5, dtype=np.int64),
    }

    try:
        msg = pack_pose_message(data, topic="pose", version=3)
    except Exception as e:
        print(f"FAIL: {e}")
        return False

    # Format: [topic_bytes][1280-byte header][binary data]
    topic_str = "pose"
    topic_bytes = topic_str.encode("utf-8")
    header_bytes = msg[len(topic_bytes):len(topic_bytes) + 1280]
    header = json.loads(header_bytes.rstrip(b"\x00").decode("utf-8"))

    print(f"  topic: '{topic_str}'")
    print(f"  version: {header.get('v')}")
    print(f"  fields: {[f['name'] for f in header.get('fields', [])]}")

    required = {"smpl_pose", "smpl_joints", "body_quat_w",
                "joint_pos", "joint_vel", "frame_index"}
    present = {f["name"] for f in header.get("fields", [])}
    missing = required - present
    if missing:
        print(f"FAIL: missing fields {missing}")
        return False

    print("PASSED")
    return True


# ---------------------------------------------------------------------------
# Mock publisher
# ---------------------------------------------------------------------------
def run_mock_publisher(args: argparse.Namespace):
    """Publish stationary mock pose without PN-Link hardware.

    body_poses_np positions follow the legacy global-position path:
    pelvis around 1 m, feet near the floor.
    """
    pub = ZmqPosePublisher(bind_addr=args.zmq_bind, topic=args.topic)
    builder = SonicV3PoseBuilder(
        num_frames=args.num_frames_to_send,
        allow_root_local_fallback=args.allow_root_local_smpl_fallback,
    )

    body = np.zeros((24, 7), dtype=np.float32)
    ID = [0, 0, 0, 1]
    body[:] = [0, 0, 0, 0, 0, 0, 1]

    # Global standing pose: pelvis around 1 m, head up (+z), feet near floor.
    body[0] = [0, 0, 1.00] + ID                 # root (pelvis)
    body[3] = [0, 0, 1.15] + ID                 # spine
    body[6] = [0, 0, 1.30] + ID                 # spine1
    body[9] = [0, 0, 1.45] + ID                 # spine2
    body[12] = [0, 0, 1.60] + ID                # neck
    body[15] = [0, 0, 1.75] + ID                # head
    body[16] = [0.18, 0, 1.52] + ID             # l_shoulder
    body[17] = [-0.18, 0, 1.52] + ID            # r_shoulder
    body[18] = [0.35, 0, 1.35] + ID             # l_elbow
    body[19] = [-0.35, 0, 1.35] + ID            # r_elbow
    body[20] = [0.50, 0, 1.18] + ID             # l_wrist
    body[21] = [-0.50, 0, 1.18] + ID            # r_wrist
    body[1] = [0.09, 0, 0.94] + ID              # l_hip
    body[2] = [-0.09, 0, 0.94] + ID             # r_hip
    body[4] = [0.09, 0, 0.55] + ID              # l_knee
    body[5] = [-0.09, 0, 0.55] + ID             # r_knee
    body[7] = [0.09, 0, 0.12] + ID              # l_ankle
    body[8] = [-0.09, 0, 0.12] + ID             # r_ankle
    body[10] = [0.09, 0.10, 0.12] + ID          # l_foot (toe forward)
    body[11] = [-0.09, 0.10, 0.12] + ID         # r_foot

    print(f"Publishing mock pose to {args.zmq_bind}, press Ctrl-C to stop.")

    try:
        while True:
            v3 = builder.compute(body)
            pub.publish(v3)
            time.sleep(1.0 / args.target_fps)
    except KeyboardInterrupt:
        print("\nMock publisher stopped.")
    finally:
        pub.close()


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="PN-Link MCP Bridge → SONIC ZMQ v3")

    g = p.add_argument_group("PN-Link")
    g.add_argument("--pnlink-local-ip")
    g.add_argument("--pnlink-local-port", type=int)
    g.add_argument("--pnlink-server-ip")
    g.add_argument("--pnlink-server-port", type=int)

    g = p.add_argument_group("ZMQ")
    g.add_argument("--zmq-bind", default="tcp://*:5556")
    g.add_argument("--topic", default="pose")

    g = p.add_argument_group("Streaming")
    g.add_argument("--target-fps", type=int, default=50)
    g.add_argument("--num-frames-to-send", type=int, default=5)
    g.add_argument("--unit-scale", type=float, default=0.01)
    g.add_argument("--axis-map", type=str, default="zxy",
                    help="Axis permutation string, e.g. 'zxy'")
    g.add_argument("--axis-sign", type=str, default="1,1,1",
                    help="Axis sign, e.g. '1,1,1' or '-1,1,1'")
    g.add_argument("--print-rate", action="store_true")
    g.add_argument("--record-dir", default="")

    g = p.add_argument_group("Debug")
    g.add_argument("--dry-run", action="store_true")
    g.add_argument("--print-joints", action="store_true")
    g.add_argument("--debug-pose", action="store_true")
    g.add_argument("--debug-pose-interval", type=int, default=10,
                   help="Print debug pose every N received frames when --debug-pose is set")
    g.add_argument("--validate-smpl", action="store_true")
    g.add_argument(
        "--allow-root-local-smpl-fallback",
        action="store_true",
        help=(
            "Deprecated compatibility flag. The default PN-Link path no longer "
            "requires the PICO SMPL helper."
        ),
    )
    g.add_argument("--self-test-zmq", action="store_true")
    g.add_argument("--publish-mock", action="store_true")

    return p


def main():
    args = build_parser().parse_args()

    # Parse axis parameters
    axis_order = {"x": 0, "y": 1, "z": 2}
    args.axis_map = [axis_order[c] for c in args.axis_map.lower() if c in axis_order]
    args.axis_sign = [int(s) for s in args.axis_sign.split(",")]

    if args.self_test_zmq:
        sys.exit(0 if run_self_test_zmq() else 1)

    if args.publish_mock:
        run_mock_publisher(args)
        return

    if not _PNLINK_AVAILABLE:
        print(f"ERROR: PN-Link SDK not available.\n"
              f"  Import: {_PNLINK_IMPORT_ERROR}\n"
              f"  Expected at: {_PNLINK_SDK_DIR}")
        sys.exit(1)

    bridge = PNLinkMCPBridge(args)
    print("PNLinkMCPBridge ready.  Keys: N=start capture, C=calibrate, "
          "O=resume body, ESC=exit")
    try:
        bridge.main()
    except KeyboardInterrupt:
        print("\nBridge stopped.")
    finally:
        bridge.cleanup()


if __name__ == "__main__":
    main()
