#!/usr/bin/env python3
"""
PN-Link ROS2 /joint_states → SONIC ZMQ Protocol v1 Bridge.

Thin bridge layer between PN-Link ROS2 joint-state output and SONIC ZMQ v1
joint-based encode mode 0. Subscribes to /joint_states (53 joints from
PN-Link retarget), extracts 29 G1 body joints by name, remaps to IsaacLab
order, applies safety filters, and publishes via ZMQ PUB.

Usage:
    # Self-test (no ROS2 needed)
    PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py --self-test-pack

    # Dry-run: subscribe, print, don't publish ZMQ
    PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py --dry-run --print-rate --mode upper

    # Full bridge
    PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py --mode upper --publish-hz 50 --chunk-size 5 --print-rate

References:
    PN-Link: mocap_main_robot_ros2.py → /joint_states (53 joints)
    ZMQ v1:  docs/source/tutorials/zmq.md
    G1 limits: decoupled_wbc/control/robot_model/supplemental_info/g1/g1_supplemental_info.py
"""

import argparse
from collections import deque
import json
import os
import sys
import time
from typing import Any, Optional

import numpy as np

# ---------------------------------------------------------------------------
# Path setup
# ---------------------------------------------------------------------------
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from gear_sonic.utils.teleop.zmq.zmq_planner_sender import pack_pose_message

# ---------------------------------------------------------------------------
# ROS2 imports (lazy: --self-test-pack doesn't need them)
# ---------------------------------------------------------------------------
rclpy = None
JointState = None

def _ensure_ros2():
    """Late-import ROS2 so --self-test-pack works without ROS2.

    When ``PYTHONPATH=.`` is set it can shadow the ROS2 site-packages path.
    We detect AMENT_PREFIX_PATH (set by sourcing ROS2's setup.bash) and
    inject the matching site-packages directory so the import still succeeds.
    """
    global rclpy, JointState
    if rclpy is not None:
        return

    # First attempt: normal import (works when PYTHONPATH preserves ROS2 paths).
    try:
        import rclpy as _rclpy  # noqa: F811
        from sensor_msgs.msg import JointState as _JointState
        rclpy = _rclpy
        JointState = _JointState
        return
    except ImportError:
        pass

    # Second attempt: use AMENT_PREFIX_PATH to locate ROS2 site-packages.
    ament_prefix = os.environ.get("AMENT_PREFIX_PATH", "")
    if ament_prefix:
        import glob as _glob
        for prefix in ament_prefix.split(os.pathsep):
            ros_site = os.path.join(prefix, "lib")
            if not os.path.isdir(ros_site):
                continue
            # Match python3.x/site-packages under lib/
            candidates = sorted(
                _glob.glob(os.path.join(ros_site, "python3.*", "site-packages")),
                reverse=True,
            )
            for sp in candidates:
                if sp not in sys.path:
                    sys.path.insert(0, sp)
        # Retry import
        try:
            import rclpy as _rclpy  # noqa: F811
            from sensor_msgs.msg import JointState as _JointState
            rclpy = _rclpy
            JointState = _JointState
            return
        except ImportError:
            pass

    raise ImportError(
        "ROS2 (rclpy + sensor_msgs) is required for live bridge.\n"
        "  Source your ROS2 setup.bash first, e.g.:\n"
        "    source /opt/ros/jazzy/setup.bash\n"
        "  Use --self-test-pack for offline testing."
    )


# ===================================================================
# Constants
# ===================================================================

# 29 G1 body joints in IsaacLab order (per ZMQ v1 protocol).
ISAACLAB_ORDER: list[str] = [
    "left_hip_pitch_joint",        # 0
    "right_hip_pitch_joint",       # 1
    "waist_yaw_joint",             # 2
    "left_hip_roll_joint",         # 3
    "right_hip_roll_joint",        # 4
    "waist_roll_joint",            # 5
    "left_hip_yaw_joint",          # 6
    "right_hip_yaw_joint",         # 7
    "waist_pitch_joint",           # 8
    "left_knee_joint",             # 9
    "right_knee_joint",            # 10
    "left_shoulder_pitch_joint",   # 11
    "right_shoulder_pitch_joint",  # 12
    "left_ankle_pitch_joint",      # 13
    "right_ankle_pitch_joint",     # 14
    "left_shoulder_roll_joint",    # 15
    "right_shoulder_roll_joint",   # 16
    "left_ankle_roll_joint",       # 17
    "right_ankle_roll_joint",      # 18
    "left_shoulder_yaw_joint",     # 19
    "right_shoulder_yaw_joint",    # 20
    "left_elbow_joint",            # 21
    "right_elbow_joint",           # 22
    "left_wrist_roll_joint",       # 23
    "right_wrist_roll_joint",      # 24
    "left_wrist_pitch_joint",      # 25
    "right_wrist_pitch_joint",     # 26
    "left_wrist_yaw_joint",        # 27
    "right_wrist_yaw_joint",       # 28
]

assert len(ISAACLAB_ORDER) == 29

# Joint groups (IsaacLab indices) for per-mode scaling.
LEG_INDICES = [0, 1, 3, 4, 6, 7, 9, 10, 13, 14, 17, 18]       # 12 joints
WAIST_INDICES = [2, 5, 8]                                        # 3 joints
ARM_INDICES = [11, 12, 15, 16, 19, 20, 21, 22]                  # 8 joints
WRIST_INDICES = [23, 24, 25, 26, 27, 28]                        # 6 joints

assert len(LEG_INDICES) + len(WAIST_INDICES) + len(ARM_INDICES) + len(WRIST_INDICES) == 29

# Per-mode group scales.
# 混合公式: publish_q[j] = safe_q[j] + scale[group] * (target_q[j] - safe_q[j])
MODE_SCALES = {
    "upper":         {"legs": 0.0, "waist": 0.0, "arms": 1.0, "wrists": 1.0},
    "waist_upper":   {"legs": 0.0, "waist": 1.0, "arms": 1.0, "wrists": 1.0},
    "full_low_gain": {"legs": 0.2, "waist": 0.3, "arms": 0.5, "wrists": 0.5},
    "full":          {"legs": 1.0, "waist": 1.0, "arms": 1.0, "wrists": 1.0},
}

# Joint limits (rad) — conservative, from g1_supplemental_info.py.
# Wrist limits filled from G1SupplementalInfo (not placeholder).
JOINT_LIMITS: dict[str, tuple[float, float]] = {
    # Left leg
    "left_hip_pitch_joint":      (-2.5307, 2.8798),
    "left_hip_roll_joint":       (-0.5236, 2.9671),
    "left_hip_yaw_joint":        (-2.7576, 2.7576),
    "left_knee_joint":           (-0.087267, 2.8798),
    "left_ankle_pitch_joint":    (-0.87267, 0.5236),
    "left_ankle_roll_joint":     (-0.2618, 0.2618),
    # Right leg
    "right_hip_pitch_joint":     (-2.5307, 2.8798),
    "right_hip_roll_joint":      (-2.9671, 0.5236),
    "right_hip_yaw_joint":       (-2.7576, 2.7576),
    "right_knee_joint":          (-0.087267, 2.8798),
    "right_ankle_pitch_joint":   (-0.87267, 0.5236),
    "right_ankle_roll_joint":    (-0.2618, 0.2618),
    # Waist
    "waist_yaw_joint":           (-2.618, 2.618),
    "waist_roll_joint":          (-0.52, 0.52),
    "waist_pitch_joint":         (-0.52, 0.52),
    # Left arm
    "left_shoulder_pitch_joint": (-3.0892, 2.6704),
    "left_shoulder_roll_joint":  (0.19, 2.2515),
    "left_shoulder_yaw_joint":   (-2.618, 2.618),
    "left_elbow_joint":          (-1.0472, 2.0944),
    "left_wrist_roll_joint":     (-1.972222054, 1.972222054),
    "left_wrist_pitch_joint":    (-1.614429558, 1.614429558),
    "left_wrist_yaw_joint":      (-1.614429558, 1.614429558),
    # Right arm
    "right_shoulder_pitch_joint": (-3.0892, 2.6704),
    "right_shoulder_roll_joint":  (-2.2515, -0.19),
    "right_shoulder_yaw_joint":   (-2.618, 2.618),
    "right_elbow_joint":          (-1.0472, 2.0944),
    "right_wrist_roll_joint":     (-1.972222054, 1.972222054),
    "right_wrist_pitch_joint":    (-1.614429558, 1.614429558),
    "right_wrist_yaw_joint":      (-1.614429558, 1.614429558),
}

# Safe standing pose (IsaacLab order). Zero-ish with minor stance correction.
# Real-machine deployment MUST override this with measured q.
SAFE_STANDING_Q = np.array([
    0.0,    # 0  left_hip_pitch
    0.0,    # 1  right_hip_pitch
    0.0,    # 2  waist_yaw
    0.0,    # 3  left_hip_roll
    0.0,    # 4  right_hip_roll
    0.0,    # 5  waist_roll
    0.0,    # 6  left_hip_yaw
    0.0,    # 7  right_hip_yaw
    0.0,    # 8  waist_pitch
    0.0,    # 9  left_knee
    0.0,    # 10 right_knee
    0.0,    # 11 left_shoulder_pitch
    0.0,    # 12 right_shoulder_pitch
    0.0,    # 13 left_ankle_pitch
    0.0,    # 14 right_ankle_pitch
    0.2,    # 15 left_shoulder_roll
    -0.2,   # 16 right_shoulder_roll
    0.0,    # 17 left_ankle_roll
    0.0,    # 18 right_ankle_roll
    0.0,    # 19 left_shoulder_yaw
    0.0,    # 20 right_shoulder_yaw
    0.0,    # 21 left_elbow
    0.0,    # 22 right_elbow
    0.0,    # 23 left_wrist_roll
    0.0,    # 24 right_wrist_roll
    0.0,    # 25 left_wrist_pitch
    0.0,    # 26 right_wrist_pitch
    0.0,    # 27 left_wrist_yaw
    0.0,    # 28 right_wrist_yaw
], dtype=np.float64)

# PN-Link unitree_g1/retarget.json JointState order observed from mocap_main_robot_ros2.py.
# Keep this only as a self-test fixture: live code maps by name and never slices by index.
PNLINK_G1_JOINTSTATE_ORDER: list[str] = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
    "R_thumb_MCP_joint1",
    "R_thumb_MCP_joint2",
    "R_thumb_PIP_joint",
    "R_thumb_DIP_joint",
    "R_index_MCP_joint",
    "R_index_DIP_joint",
    "R_middle_MCP_joint",
    "R_middle_DIP_joint",
    "R_ring_MCP_joint",
    "R_ring_DIP_joint",
    "R_pinky_MCP_joint",
    "R_pinky_DIP_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "L_thumb_MCP_joint1",
    "L_thumb_MCP_joint2",
    "L_thumb_PIP_joint",
    "L_thumb_DIP_joint",
    "L_index_MCP_joint",
    "L_index_DIP_joint",
    "L_middle_MCP_joint",
    "L_middle_DIP_joint",
    "L_ring_MCP_joint",
    "L_ring_DIP_joint",
    "L_pinky_MCP_joint",
    "L_pinky_DIP_joint",
]


# ===================================================================
# G1IsaacLabMapper — name-based extraction and reordering
# ===================================================================

class G1IsaacLabMapper:
    """Extract 29 body joints by name from PN-Link JointState and remap to IsaacLab order.

    PN-Link publishes 53 joints (29 body + 24 finger/hand). This mapper
    ignores finger joints, checks that all 29 required names are present,
    and produces a position array in IsaacLab order.
    """

    def __init__(self):
        self._name_to_il_idx = {name: i for i, name in enumerate(ISAACLAB_ORDER)}
        self._required_set = set(ISAACLAB_ORDER)
        self._last_missing: set[str] = set()

    def extract(self, joint_names: list[str], joint_positions: list[float]) -> Optional[np.ndarray]:
        """Extract 29-dim position array in IsaacLab order.

        Returns None if any required joint is missing.
        """
        if len(joint_names) != len(joint_positions):
            print(f"[pnlink-v1] ERROR: name/position length mismatch "
                  f"({len(joint_names)} vs {len(joint_positions)})")
            return None

        name_to_pos = dict(zip(joint_names, joint_positions))
        present = self._required_set.intersection(name_to_pos.keys())
        missing = self._required_set - present

        if missing:
            if missing != self._last_missing:
                print(f"[pnlink-v1] WARNING: missing {len(missing)} required joints: "
                      f"{sorted(missing)[:10]}{'...' if len(missing) > 10 else ''}")
                self._last_missing = missing
            return None

        self._last_missing = set()
        q = np.zeros(29, dtype=np.float64)
        for name in ISAACLAB_ORDER:
            q[self._name_to_il_idx[name]] = float(name_to_pos[name])
        return q


def parse_safe_q_data(data: Any, mapper: G1IsaacLabMapper) -> np.ndarray:
    """Parse a safe/measured pose into 29-dim IsaacLab order.

    Accepted JSON forms:
      - [29 floats]
      - {"joint_pos": [29 floats]} or {"joint_pos": [[29 floats], ...]}
      - {"name": [...], "position": [...]} using JointState-style arrays
      - {"joint_name": value, ...} mapping with the 29 required joint names
    """
    if isinstance(data, list):
        q = np.asarray(data, dtype=np.float64)
        if q.shape != (29,):
            raise ValueError(f"safe q list must have 29 values, got shape {q.shape}")
        return q

    if not isinstance(data, dict):
        raise ValueError("safe q file must contain a JSON list or object")

    if "joint_pos" in data:
        q = np.asarray(data["joint_pos"], dtype=np.float64)
        if q.ndim == 2:
            if q.shape[1] != 29:
                raise ValueError(f"safe q joint_pos must have 29 columns, got {q.shape}")
            q = q[-1]
        if q.shape != (29,):
            raise ValueError(f"safe q joint_pos must have shape (29,), got {q.shape}")
        return q

    if "name" in data and "position" in data:
        q = mapper.extract(list(data["name"]), list(data["position"]))
        if q is None:
            raise ValueError("safe q JointState object is missing required G1 joints")
        return q

    if all(name in data for name in ISAACLAB_ORDER):
        return np.array([float(data[name]) for name in ISAACLAB_ORDER], dtype=np.float64)

    raise ValueError(
        "safe q object must be a 29-value joint_pos, a JointState-style "
        "{name, position} object, or a joint-name-to-value mapping"
    )


def load_safe_q_file(path: str, mapper: G1IsaacLabMapper) -> np.ndarray:
    """Load safe/measured q from JSON and return 29-dim IsaacLab order."""
    path = os.path.expanduser(path)
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    return parse_safe_q_data(data, mapper)


# ===================================================================
# SafetyFilter — clamp, low-pass, velocity/delta limits, mode scaling, ramp
# ===================================================================

class SafetyFilter:
    """Joint-level safety filter for the PN-Link → SONIC v1 bridge.

    Responsibilities:
      - Joint limit clamping (hard clamp to JOINT_LIMITS)
      - First-order low-pass filter on joint positions
      - Velocity magnitude limit
      - Per-mode group scaling (upper / waist_upper / full_low_gain / full)
      - Startup ramp from safe_q0 to first target_q
    """

    def __init__(
        self,
        mode: str = "upper",
        lowpass_alpha: float = 0.35,
        max_vel_rad_s: float = 8.0,
        max_delta_rad: float = 0.35,
        ramp_time: float = 2.0,
    ):
        self.mode = mode
        self.lowpass_alpha = lowpass_alpha
        self.max_vel_rad_s = max_vel_rad_s
        self.max_delta_rad = max_delta_rad
        self.ramp_time = ramp_time

        # Group scales (set by mode)
        scales = MODE_SCALES.get(mode, MODE_SCALES["upper"])
        # Build per-index scale array
        self._group_scale = np.ones(29, dtype=np.float64)
        for idx in LEG_INDICES:
            self._group_scale[idx] = scales["legs"]
        for idx in WAIST_INDICES:
            self._group_scale[idx] = scales["waist"]
        for idx in ARM_INDICES:
            self._group_scale[idx] = scales["arms"]
        for idx in WRIST_INDICES:
            self._group_scale[idx] = scales["wrists"]

        # Build joint limit arrays (low, high) in IsaacLab order
        self._limit_low = np.array([JOINT_LIMITS[name][0] for name in ISAACLAB_ORDER], dtype=np.float64)
        self._limit_high = np.array([JOINT_LIMITS[name][1] for name in ISAACLAB_ORDER], dtype=np.float64)

        # State
        self._filtered_q: Optional[np.ndarray] = None        # last low-pass output
        self._last_target_q: Optional[np.ndarray] = None      # last PN-Link raw q (after clamp)
        self._last_published_q: Optional[np.ndarray] = None   # last published q (for delta check)
        self._ramp_active = True
        self._ramp_start_time: Optional[float] = None
        self._safe_q0 = SAFE_STANDING_Q.copy()
        self._ramp_start_q = self._safe_q0.copy()
        self._initial_target: Optional[np.ndarray] = None     # first PN-Link frame cached for ramp

        # Counters
        self.clamp_count: dict[str, int] = {}
        self.nan_inf_drops: int = 0
        self.delta_drops: int = 0

    def set_safe_q0(self, q: np.ndarray) -> None:
        """Override safe standing pose (e.g. with measured q on real robot)."""
        q = np.asarray(q, dtype=np.float64)
        if q.shape != (29,):
            raise ValueError(f"safe_q0 must have shape (29,), got {q.shape}")
        if np.any(np.isnan(q)) or np.any(np.isinf(q)):
            raise ValueError("safe_q0 contains NaN or Inf")

        safe_q = np.clip(q, self._limit_low, self._limit_high)
        if np.any(safe_q != q):
            print("[pnlink-v1] WARNING: safe_q0 was outside joint limits and has been clamped")

        self._safe_q0 = safe_q.copy()
        self._ramp_start_q = safe_q.copy()
        if self._filtered_q is None:
            self._filtered_q = safe_q.copy()

    def clamp_to_limits(self, raw_q: np.ndarray) -> Optional[np.ndarray]:
        """Clamp a raw 29-dim target to joint limits for debug visualization."""
        raw_q = np.asarray(raw_q, dtype=np.float64)
        if raw_q.shape != (29,):
            return None
        if np.any(np.isnan(raw_q)) or np.any(np.isinf(raw_q)):
            return None
        return np.clip(raw_q, self._limit_low, self._limit_high).astype(np.float32)

    def reset_ramp(self, start_q: Optional[np.ndarray] = None) -> None:
        """Restart the startup ramp (e.g. after pause/resume)."""
        if start_q is None:
            self._ramp_start_q = self._safe_q0.copy()
        else:
            start_q = np.asarray(start_q, dtype=np.float64)
            if start_q.shape != (29,):
                raise ValueError(f"ramp start q must have shape (29,), got {start_q.shape}")
            self._ramp_start_q = np.clip(start_q, self._limit_low, self._limit_high).copy()
        self._ramp_active = True
        self._ramp_start_time = None
        self._initial_target = None
        self._filtered_q = None

    def process(self, raw_q: np.ndarray, dt_since_last: float) -> Optional[np.ndarray]:
        """Apply full safety pipeline. Returns safe 29-dim q or None if rejected."""
        if raw_q.shape != (29,):
            return None

        # --- NaN/Inf check -------------------------------------------------
        if np.any(np.isnan(raw_q)) or np.any(np.isinf(raw_q)):
            self.nan_inf_drops += 1
            if self.nan_inf_drops % 50 == 1:
                print(f"[pnlink-v1] WARNING: NaN/Inf detected in raw_q "
                      f"(total drops: {self.nan_inf_drops})")
            # Hold previous safe value
            return self._last_published_q

        # --- Joint limit clamp ---------------------------------------------
        clamped = np.clip(raw_q, self._limit_low, self._limit_high)
        violations = (raw_q != clamped)
        if np.any(violations):
            for i in np.where(violations)[0]:
                name = ISAACLAB_ORDER[i]
                self.clamp_count[name] = self.clamp_count.get(name, 0) + 1
                if self.clamp_count[name] <= 3:  # print first few occurrences
                    print(f"[pnlink-v1] clamp {name}: raw={raw_q[i]:.4f} -> safe={clamped[i]:.4f}")

        # Apply mode scaling before delta limiting so disabled joints (e.g.
        # legs/waist in upper mode) do not trigger noisy delta warnings.
        effective_target = self._safe_q0 + self._group_scale * (clamped - self._safe_q0)
        effective_target = np.clip(effective_target, self._limit_low, self._limit_high)

        self._last_target_q = effective_target

        # --- Startup ramp --------------------------------------------------
        now = time.time()
        if self._ramp_active:
            if self._initial_target is None:
                # First received frame → cache as target, start ramp
                self._initial_target = effective_target.copy()
                self._ramp_start_time = now
                self._filtered_q = self._ramp_start_q.copy()
                print(f"[pnlink-v1] ramp start: ramp_start_q → target, "
                      f"duration={self.ramp_time:.1f}s, "
                      f"mode={self.mode}")

            elapsed = now - self._ramp_start_time
            if elapsed >= self.ramp_time:
                self._ramp_active = False
                print(f"[pnlink-v1] ramp complete after {elapsed:.2f}s")
            else:
                # Linear interpolation from ramp_start_q to initial_target
                t = elapsed / self.ramp_time
                # Smoothstep for gentler start
                t_smooth = t * t * (3.0 - 2.0 * t)
                ramp_target = self._ramp_start_q + t_smooth * (self._initial_target - self._ramp_start_q)
                effective_target = ramp_target

        # --- Low-pass filter -----------------------------------------------
        if self._filtered_q is None:
            self._filtered_q = effective_target.copy()
        else:
            alpha = max(0.0, min(1.0, self.lowpass_alpha))
            self._filtered_q = alpha * effective_target + (1.0 - alpha) * self._filtered_q

        # --- Per-step delta limit (skip during ramp — ramp naturally limits) ---
        if not self._ramp_active and self._last_published_q is not None:
            delta = self._filtered_q - self._last_published_q
            max_abs_delta = np.max(np.abs(delta))
            if max_abs_delta > self.max_delta_rad:
                self.delta_drops += 1
                if self.delta_drops % 10 == 1:
                    print(f"[pnlink-v1] WARNING: max delta {max_abs_delta:.4f} > "
                          f"limit {self.max_delta_rad} (total: {self.delta_drops})")
                # Clamp delta per joint, anchored at last published q
                delta = np.clip(delta, -self.max_delta_rad, self.max_delta_rad)
                self._filtered_q = self._last_published_q + delta

        # Final clamp to joint limits
        result = np.clip(self._filtered_q, self._limit_low, self._limit_high)

        self._last_published_q = result.copy()
        return result.astype(np.float32)

    def get_velocity(self, dt: float, prev_q: Optional[np.ndarray]) -> np.ndarray:
        """Compute joint velocity via finite difference.

        Returns zero velocity if dt is invalid or no previous frame exists.
        """
        if prev_q is None or dt <= 0.0 or dt > 0.5:
            return np.zeros(29, dtype=np.float32)
        if self._last_published_q is None:
            return np.zeros(29, dtype=np.float32)

        vel = (self._last_published_q - prev_q) / dt
        vel = np.clip(vel, -self.max_vel_rad_s, self.max_vel_rad_s)
        return vel.astype(np.float32)

    @property
    def group_scales(self) -> dict:
        scales = MODE_SCALES.get(self.mode, MODE_SCALES["upper"])
        return dict(scales)

    def print_status(self) -> None:
        """Print current filter status."""
        print(f"[pnlink-v1] SafetyFilter mode={self.mode} "
              f"scales={self.group_scales} "
              f"ramp={'active' if self._ramp_active else 'done'} "
              f"alpha={self.lowpass_alpha} "
              f"max_vel={self.max_vel_rad_s} rad/s "
              f"max_delta={self.max_delta_rad} rad")
        if self.clamp_count:
            total = sum(self.clamp_count.values())
            print(f"[pnlink-v1] clamp count: {total} total across "
                  f"{len(self.clamp_count)} joints")
        if self.nan_inf_drops:
            print(f"[pnlink-v1] NaN/Inf drops: {self.nan_inf_drops}")
        if self.delta_drops:
            print(f"[pnlink-v1] delta-limit drops: {self.delta_drops}")


# ===================================================================
# V1PoseBuilder — assemble ZMQ v1 pose dict
# ===================================================================

class V1PoseBuilder:
    """Build SONIC ZMQ v1 pose_data dict with an N-frame rolling buffer."""

    def __init__(self, chunk_size: int = 5):
        if chunk_size < 1:
            raise ValueError(f"chunk_size must be >= 1, got {chunk_size}")
        self.chunk_size = int(chunk_size)
        self._next_frame_index: int = 0
        self._history: deque[tuple[np.ndarray, np.ndarray, np.ndarray, int]] = deque(
            maxlen=self.chunk_size,
        )

    def build(
        self,
        joint_q: np.ndarray,     # [29] float
        joint_v: np.ndarray,     # [29] float
        body_quat_w: Optional[np.ndarray] = None,  # [4] float
    ) -> dict:
        """Build v1 pose_data dict with the latest N published frames.

        v1 required fields:
          - joint_pos  [N, 29] float32
          - joint_vel  [N, 29] float32
          - body_quat_w [N, 4] float32
          - frame_index [N] int64
        """
        N = self.chunk_size

        if body_quat_w is None:
            body_quat_w = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)

        q_frame = joint_q.reshape(29).astype(np.float32).copy()
        v_frame = joint_v.reshape(29).astype(np.float32).copy()
        quat_frame = body_quat_w.reshape(4).astype(np.float32).copy()

        if not self._history and N > 1:
            # Prime the first chunk with identical poses but unique frame_index
            # values. The receiver sees stable shapes and monotonic indices.
            for _ in range(N - 1):
                self._history.append((
                    q_frame.copy(),
                    v_frame.copy(),
                    quat_frame.copy(),
                    self._next_frame_index,
                ))
                self._next_frame_index += 1

        self._history.append((
            q_frame,
            v_frame,
            quat_frame,
            self._next_frame_index,
        ))
        self._next_frame_index += 1

        frames = list(self._history)

        joint_pos_buf = np.stack([item[0] for item in frames], axis=0)
        joint_vel_buf = np.stack([item[1] for item in frames], axis=0)
        body_buf = np.stack([item[2] for item in frames], axis=0)
        frame_buf = np.array([item[3] for item in frames], dtype=np.int64)

        return {
            "joint_pos": joint_pos_buf,
            "joint_vel": joint_vel_buf,
            "body_quat_w": body_buf,
            "frame_index": frame_buf,
        }

    def build_single(self, joint_q: np.ndarray, joint_v: np.ndarray,
                     body_quat_w: Optional[np.ndarray] = None) -> dict:
        """Single-frame variant (N=1)."""
        old_history = self._history
        old_chunk = self.chunk_size
        self.chunk_size = 1
        self._history = deque(maxlen=1)
        try:
            return self.build(joint_q, joint_v, body_quat_w)
        finally:
            self.chunk_size = old_chunk
            self._history = old_history


# ===================================================================
# ZmqV1Publisher — ZMQ PUB for v1 pose messages
# ===================================================================

class ZmqV1Publisher:
    """ZMQ PUB socket for SONIC Protocol v1 pose messages."""

    def __init__(self, bind_addr: str = "tcp://*:5556", topic: str = "pose"):
        import zmq

        self.bind_addr = bind_addr
        self.topic = topic
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.PUB)
        self.socket.setsockopt(zmq.LINGER, 500)
        self.socket.bind(bind_addr)
        print(f"[pnlink-v1] ZMQ PUB bound to {bind_addr}, topic='{topic}'")

    def publish(self, v1_data: dict) -> None:
        """Pack and send v1 pose message."""
        msg = pack_pose_message(v1_data, topic=self.topic, version=1)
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


# ===================================================================
# PnlinkJointStateBuffer — thread-safe ring buffer for JointState
# ===================================================================

class PnlinkJointStateBuffer:
    """Stores the most recent PN-Link JointState with timestamp checks."""

    def __init__(self, stale_timeout: float = 0.3):
        self.stale_timeout = stale_timeout
        self._names: list[str] = []
        self._positions: list[float] = []
        self._stamp_sec: float = 0.0
        self._stamp_nanosec: int = 0
        self._arrival_time: float = 0.0
        self._has_data: bool = False
        self._seq: int = 0

    def update(self, msg) -> None:
        """Store the latest JointState message."""
        self._names = list(msg.name)
        self._positions = list(msg.position)
        self._stamp_sec = float(msg.header.stamp.sec)
        self._stamp_nanosec = int(msg.header.stamp.nanosec)
        self._arrival_time = time.time()
        self._has_data = True
        self._seq += 1

    @property
    def names(self) -> list[str]:
        return self._names

    @property
    def positions(self) -> list[float]:
        return self._positions

    @property
    def stamp_seconds(self) -> float:
        return self._stamp_sec + self._stamp_nanosec * 1e-9

    @property
    def arrival_time(self) -> float:
        return self._arrival_time

    @property
    def seq(self) -> int:
        return self._seq

    @property
    def is_stale(self) -> bool:
        if not self._has_data:
            return True
        return (time.time() - self._arrival_time) > self.stale_timeout

    @property
    def has_data(self) -> bool:
        return self._has_data

    def time_since_last(self) -> float:
        """Seconds since last received frame."""
        if not self._has_data:
            return float("inf")
        return time.time() - self._arrival_time


# ===================================================================
# PnlinkRos2V1Bridge — main ROS2 node
# ===================================================================

class PnlinkRos2V1Bridge:
    """ROS2 node: subscribe /joint_states → publish ZMQ v1.

    Coordinates all sub-modules:
      - PnlinkJointStateBuffer: stores latest JointState
      - G1IsaacLabMapper: extracts 29 joints
      - SafetyFilter: clamps, filters, scales
      - V1PoseBuilder: builds v1 dict
      - ZmqV1Publisher: sends via ZMQ PUB
    """

    def __init__(self, args: argparse.Namespace):
        _ensure_ros2()

        self.args = args
        self.dry_run = args.dry_run
        self.print_rate = args.print_rate
        self.print_joints = args.print_joints
        self.publish_hz = args.publish_hz
        self._body_quat_w = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)

        if args.body_quat_source != "identity":
            raise ValueError(
                "--body-quat-source pnlink-root is not implemented in this ROS2 "
                "JointState-only bridge. Use identity until PN-Link root rotation "
                "is published and verified as wxyz."
            )

        # Sub-modules
        self.buffer = PnlinkJointStateBuffer(stale_timeout=args.stale_timeout)
        self.mapper = G1IsaacLabMapper()
        self.measured_mapper = G1IsaacLabMapper()
        self.safety = SafetyFilter(
            mode=args.mode,
            lowpass_alpha=args.lowpass_alpha,
            max_vel_rad_s=args.max_vel_rad_s,
            max_delta_rad=args.max_delta_rad,
            ramp_time=args.ramp_time,
        )
        self.builder = V1PoseBuilder(chunk_size=args.chunk_size)
        self.raw_builder = V1PoseBuilder(chunk_size=args.chunk_size)
        self._safe_q_ready = not bool(args.measured_q_topic)
        self._last_wait_measured_report = 0.0

        if args.safe_q_file:
            safe_q0 = load_safe_q_file(args.safe_q_file, self.mapper)
            self.safety.set_safe_q0(safe_q0)
            self._safe_q_ready = True
            print(f"[pnlink-v1] loaded safe_q0 from {args.safe_q_file}")

        # ZMQ publisher (None if dry-run)
        self._publisher: Optional[ZmqV1Publisher] = None
        self._raw_publisher: Optional[ZmqV1Publisher] = None
        if not self.dry_run:
            self._publisher = ZmqV1Publisher(bind_addr=args.bind, topic=args.topic)
            if args.raw_bind:
                self._raw_publisher = ZmqV1Publisher(bind_addr=args.raw_bind, topic=args.raw_topic)

        # ROS2 node
        self._node = rclpy.create_node("pnlink_ros2_v1_bridge")
        self._sub = self._node.create_subscription(
            JointState, args.ros_topic, self._joint_state_callback, 10,
        )
        self._measured_sub = None
        if args.measured_q_topic:
            self._measured_sub = self._node.create_subscription(
                JointState, args.measured_q_topic, self._measured_q_callback, 10,
            )
            print(f"[pnlink-v1] waiting for measured safe_q0 on {args.measured_q_topic}")
        self._timer = self._node.create_timer(
            1.0 / args.publish_hz, self._publish_callback,
        )

        # Statistics
        self._pub_count: int = 0
        self._total_pub_count: int = 0
        self._sub_count: int = 0
        self._last_report_time = time.time()
        self._report_interval = 5.0
        self._stale_reported = False

        # Previous published q (for velocity differential)
        self._prev_published_q: Optional[np.ndarray] = None
        self._prev_publish_time: Optional[float] = None
        self._prev_source_stamp: Optional[float] = None
        self._prev_arrival_time: Optional[float] = None
        self._last_source_seq: int = 0
        self._cleaned_up = False

        self._node.get_logger().info(
            f"PnlinkRos2V1Bridge started: mode={args.mode}, "
            f"publish_hz={args.publish_hz}, chunk={args.chunk_size}, "
            f"dry_run={self.dry_run}"
        )

    # ---- Callbacks ----------------------------------------------------------

    def _joint_state_callback(self, msg) -> None:
        """Store incoming JointState."""
        self.buffer.update(msg)
        self._sub_count += 1
        if self._stale_reported and not self.buffer.is_stale:
            self._stale_reported = False
            if self._prev_published_q is not None:
                self.safety.reset_ramp(start_q=self._prev_published_q)
                self._prev_publish_time = None
            print("[pnlink-v1] data resumed after stale period; ramp reset from last safe frame")

    def _measured_q_callback(self, msg) -> None:
        """Initialize safe_q0 from an actual robot measured JointState."""
        if self._safe_q_ready:
            return

        measured_q = self.measured_mapper.extract(list(msg.name), list(msg.position))
        if measured_q is None:
            return

        self.safety.set_safe_q0(measured_q)
        self._safe_q_ready = True
        print(f"[pnlink-v1] measured safe_q0 initialized from {self.args.measured_q_topic}")

    def _compute_dt_for_velocity(self) -> float:
        """Use ROS stamp for new source frames, otherwise publish cadence.

        Returning 0.0 intentionally makes get_velocity() emit zero velocity.
        """
        now = time.time()

        if self.buffer.seq != self._last_source_seq:
            stamp = self.buffer.stamp_seconds
            arrival_time = self.buffer.arrival_time
            stamp_dt: Optional[float] = None
            arrival_dt: Optional[float] = None

            if self._prev_source_stamp is not None and stamp > 0.0:
                stamp_dt = stamp - self._prev_source_stamp
            if self._prev_arrival_time is not None:
                arrival_dt = arrival_time - self._prev_arrival_time

            if stamp > 0.0:
                self._prev_source_stamp = stamp
            self._prev_arrival_time = arrival_time
            self._last_source_seq = self.buffer.seq

            if stamp_dt is not None and 0.0 < stamp_dt <= 0.5:
                return stamp_dt
            if arrival_dt is not None and 0.0 < arrival_dt <= 0.5:
                if stamp_dt is not None:
                    print(f"[pnlink-v1] WARNING: invalid ROS stamp dt={stamp_dt:.4f}s, "
                          "using arrival dt")
                return arrival_dt

            bad_dt = stamp_dt if stamp_dt is not None else arrival_dt
            if bad_dt is not None:
                print(f"[pnlink-v1] WARNING: invalid source dt={bad_dt:.4f}s, zeroing velocity")
            return 0.0

        if self._prev_publish_time is None:
            return 0.0

        dt = now - self._prev_publish_time
        if dt <= 0.0 or dt > 0.5:
            return 0.0
        return dt

    def _publish_callback(self) -> None:
        """Timer callback: process latest data and publish ZMQ v1."""
        if not self.buffer.has_data:
            return

        if not self._safe_q_ready:
            now = time.time()
            if now - self._last_wait_measured_report > 2.0:
                print("[pnlink-v1] waiting for measured safe_q0 before publishing")
                self._last_wait_measured_report = now
            return

        # Check stale
        if self.buffer.is_stale:
            if not self._stale_reported:
                age = self.buffer.time_since_last()
                print(f"[pnlink-v1] WARNING: data stale for {age:.2f}s "
                      f"(timeout={self.buffer.stale_timeout}s), holding last safe frame")
                self._stale_reported = True
            if self._prev_published_q is not None:
                # Re-publish last safe frame with zero velocity
                self._publish_frame(
                    self._prev_published_q,
                    np.zeros(29, dtype=np.float32),
                )
            return

        # Extract 29 joints
        raw_q = self.mapper.extract(self.buffer.names, self.buffer.positions)
        if raw_q is None:
            return

        # Compute dt from ROS2 header stamp for new PN-Link frames, with
        # publish-cadence dt for repeated/resampled frames.
        dt = self._compute_dt_for_velocity()

        # Optional raw/clamped debug stream. This is pre-mode, pre-lowpass,
        # pre-delta, and pre-ramp; it is still clamped to joint limits so the
        # viewer cannot display wildly invalid values.
        if self._raw_publisher is not None:
            raw_clamped_q = self.safety.clamp_to_limits(raw_q)
            if raw_clamped_q is not None:
                self._publish_raw_frame(
                    raw_clamped_q,
                    np.zeros(29, dtype=np.float32),
                )

        # Safety filter
        safe_q = self.safety.process(raw_q, dt)
        if safe_q is None:
            return

        # Velocity
        vel = self.safety.get_velocity(dt, self._prev_published_q)

        # Publish
        self._publish_frame(safe_q, vel)

        self._prev_published_q = safe_q.copy()
        self._prev_publish_time = time.time()

    def _publish_frame(self, q: np.ndarray, v: np.ndarray) -> None:
        """Pack and publish (or print) a single frame."""
        v1_data = self.builder.build(
            joint_q=q,
            joint_v=v,
            body_quat_w=self._body_quat_w,
        )

        if self._publisher is not None:
            self._publisher.publish(v1_data)

        self._pub_count += 1
        self._total_pub_count += 1

        # Print joints on first few frames
        if self.print_joints and self._total_pub_count <= 3:
            print(f"[pnlink-v1] frame {self._total_pub_count} joint_pos (rad):")
            for i, name in enumerate(ISAACLAB_ORDER):
                print(f"  {i:2d} {name:<30} q={q[i]:+.4f}  v={v[i]:+.4f}")

        # Periodic rate report
        if self.print_rate:
            now = time.time()
            elapsed = now - self._last_report_time
            if elapsed >= self._report_interval:
                pub_hz = self._pub_count / elapsed
                sub_hz = self._sub_count / elapsed
                print(f"[pnlink-v1] sub={self._sub_count} ({sub_hz:.1f} Hz)  "
                      f"pub={self._pub_count} ({pub_hz:.1f} Hz)  "
                      f"mode={self.args.mode}  "
                      f"ramp={'active' if self.safety._ramp_active else 'done'}")
                self._pub_count = 0
                self._sub_count = 0
                self._last_report_time = now

    def _publish_raw_frame(self, q: np.ndarray, v: np.ndarray) -> None:
        """Publish a raw/clamped debug frame on the optional raw ZMQ stream."""
        if self._raw_publisher is None:
            return

        v1_data = self.raw_builder.build(
            joint_q=q,
            joint_v=v,
            body_quat_w=self._body_quat_w,
        )
        self._raw_publisher.publish(v1_data)

    # ---- Lifecycle ----------------------------------------------------------

    def spin(self) -> None:
        """Block until shutdown."""
        try:
            rclpy.spin(self._node)
        except KeyboardInterrupt:
            print("\n[pnlink-v1] Keyboard interrupt.")
        finally:
            self.cleanup()

    def cleanup(self) -> None:
        if self._cleaned_up:
            return
        self._cleaned_up = True
        self.safety.print_status()
        if self._publisher is not None:
            self._publisher.close()
            self._publisher = None
        if self._raw_publisher is not None:
            self._raw_publisher.close()
            self._raw_publisher = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        if rclpy is not None:
            try:
                rclpy.shutdown()
            except Exception:
                pass


# ===================================================================
# Self-test: verify mapping and ZMQ v1 packing without ROS2
# ===================================================================

def run_self_test():
    """Offline self-test: simulate 53-joint PN-Link data, verify mapping and v1 pack."""
    print("=" * 70)
    print("PN-Link v1 self-test-pack")
    print("=" * 70)

    # 1. Construct mock 53-joint data
    mock_names = list(PNLINK_G1_JOINTSTATE_ORDER)

    assert len(mock_names) == 53, f"Expected 53, got {len(mock_names)}"

    # Non-zero positions for body joints, zero for fingers
    mock_positions = []
    for name in mock_names:
        if name in ISAACLAB_ORDER:
            idx = ISAACLAB_ORDER.index(name)
            mock_positions.append(0.1 * (idx + 1))  # distinctive values
        else:
            mock_positions.append(0.0)

    print(f"Mock JointState: {len(mock_names)} joints")
    print(f"Mock body positions: {[f'{v:.1f}' for v in mock_positions[:29]]}")

    # 2. Test mapper
    mapper = G1IsaacLabMapper()
    q = mapper.extract(mock_names, mock_positions)
    assert q is not None, "FAIL: mapper returned None"
    assert q.shape == (29,), f"FAIL: expected (29,), got {q.shape}"
    assert not np.any(np.isnan(q)), "FAIL: NaN in extracted q"
    assert not np.any(np.isinf(q)), "FAIL: Inf in extracted q"
    print(f"Mapper: extracted q shape={q.shape}, "
          f"first 5=[{', '.join(f'{v:.1f}' for v in q[:5])}]")

    # Verify order: left_hip_pitch=0.1 (idx 0), right_hip_pitch=0.2 (idx 1)
    assert abs(q[0] - 0.1) < 1e-6, f"FAIL: wrong order at idx 0: {q[0]}"
    assert abs(q[1] - 0.2) < 1e-6, f"FAIL: wrong order at idx 1: {q[1]}"
    assert abs(q[28] - 2.9) < 1e-6, f"FAIL: wrong order at idx 28: {q[28]}"
    print("Mapper order verified OK")

    safe_from_jointstate = parse_safe_q_data(
        {"name": mock_names, "position": mock_positions},
        mapper,
    )
    assert np.allclose(safe_from_jointstate, q), "FAIL: safe_q JointState parser mismatch"
    safe_from_mapping = parse_safe_q_data(
        {name: float(i) * 0.01 for i, name in enumerate(ISAACLAB_ORDER)},
        mapper,
    )
    assert safe_from_mapping.shape == (29,), "FAIL: safe_q mapping parser shape"
    print("safe_q parsers verified OK")

    # 3. Test missing joint detection — drop one required body joint
    drop_idx = mock_names.index("right_wrist_yaw_joint")
    partial_names = mock_names[:drop_idx] + mock_names[drop_idx + 1:]
    partial_positions = mock_positions[:drop_idx] + mock_positions[drop_idx + 1:]
    q_missing = mapper.extract(partial_names, partial_positions)
    assert q_missing is None, "FAIL: should return None when joints missing"
    print("Missing joint detection OK")

    # 4. Test SafetyFilter
    sf = SafetyFilter(mode="upper", max_vel_rad_s=8.0, max_delta_rad=0.35, ramp_time=0.1)
    safe_q = sf.process(q, dt_since_last=0.02)
    assert safe_q is not None, "FAIL: SafetyFilter returned None"
    assert safe_q.shape == (29,), f"FAIL: expected (29,), got {safe_q.shape}"
    print(f"SafetyFilter: mode=upper, output shape={safe_q.shape}, "
          f"clamp_count={len(sf.clamp_count)}")

    # Test clamp: feed out-of-range value
    bad_q = q.copy()
    bad_q[15] = 999.0  # left_shoulder_roll max is 2.2515
    # Reset filter state — need new filter for clean test
    sf2 = SafetyFilter(mode="upper", ramp_time=0.0)
    sf2._ramp_active = False  # skip ramp for this test
    _ = sf2.process(bad_q, dt_since_last=0.02)
    assert "left_shoulder_roll_joint" in sf2.clamp_count, \
        "FAIL: clamp not triggered for out-of-range value"
    print(f"Clamp test OK: {sf2.clamp_count}")

    # 5. Test V1PoseBuilder
    builder = V1PoseBuilder(chunk_size=5)
    vel = np.zeros(29, dtype=np.float32)
    body_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
    v1_data = builder.build(joint_q=q.astype(np.float32), joint_v=vel, body_quat_w=body_quat)
    v1_data_2 = builder.build(
        joint_q=(q + 0.01).astype(np.float32),
        joint_v=np.ones(29, dtype=np.float32),
        body_quat_w=body_quat,
    )
    assert v1_data["frame_index"].tolist() == [0, 1, 2, 3, 4], \
        f"FAIL: initial chunk frame_index {v1_data['frame_index']}"
    assert v1_data_2["frame_index"][-1] == 5, \
        "FAIL: rolling chunk frame index did not advance after priming"
    assert np.allclose(v1_data_2["joint_pos"][-1], q + 0.01), \
        "FAIL: rolling chunk did not keep latest frame"

    assert "joint_pos" in v1_data, "FAIL: missing joint_pos"
    assert "joint_vel" in v1_data, "FAIL: missing joint_vel"
    assert "body_quat_w" in v1_data, "FAIL: missing body_quat_w"
    assert "frame_index" in v1_data, "FAIL: missing frame_index"

    assert v1_data["joint_pos"].shape == (5, 29), \
        f"FAIL: joint_pos shape {v1_data['joint_pos'].shape}, expected (5, 29)"
    assert v1_data["joint_vel"].shape == (5, 29), \
        f"FAIL: joint_vel shape {v1_data['joint_vel'].shape}, expected (5, 29)"
    assert v1_data["body_quat_w"].shape == (5, 4), \
        f"FAIL: body_quat_w shape {v1_data['body_quat_w'].shape}, expected (5, 4)"
    assert v1_data["frame_index"].shape == (5,), \
        f"FAIL: frame_index shape {v1_data['frame_index'].shape}, expected (5,)"

    # 6. Test ZMQ pack (version=1)
    msg = pack_pose_message(v1_data, topic="pose", version=1)
    assert msg is not None and len(msg) > 0, "FAIL: empty packed message"

    # Parse header
    topic_bytes = b"pose"
    HEADER_SIZE = 1280
    header_bytes = msg[len(topic_bytes):len(topic_bytes) + HEADER_SIZE]
    header = json.loads(header_bytes.rstrip(b"\x00").decode("utf-8"))

    print(f"\nPacked message:")
    print(f"  topic: '{topic_bytes.decode()}'")
    print(f"  version: {header.get('v')}")
    print(f"  count: {header.get('count')}")
    print(f"  endian: {header.get('endian')}")
    field_names = [f["name"] for f in header.get("fields", [])]
    print(f"  fields: {field_names}")

    # Verify v1
    assert header.get("v") == 1, f"FAIL: version={header.get('v')}, expected 1"

    required_fields = {"joint_pos", "joint_vel", "body_quat_w", "frame_index"}
    present_fields = set(field_names)
    missing = required_fields - present_fields
    assert not missing, f"FAIL: missing v1 fields: {missing}"

    # Verify payload shapes in header
    for f in header.get("fields", []):
        name = f["name"]
        shape = f["shape"]
        dtype = f["dtype"]
        if name == "joint_pos":
            assert shape == [5, 29], f"FAIL: joint_pos shape {shape}"
            assert dtype == "f32", f"FAIL: joint_pos dtype {dtype}"
        elif name == "joint_vel":
            assert shape == [5, 29], f"FAIL: joint_vel shape {shape}"
            assert dtype == "f32", f"FAIL: joint_vel dtype {dtype}"
        elif name == "body_quat_w":
            assert shape == [5, 4], f"FAIL: body_quat_w shape {shape}"
            assert dtype == "f32", f"FAIL: body_quat_w dtype {dtype}"
        elif name == "frame_index":
            assert shape == [5], f"FAIL: frame_index shape {shape}"
            assert dtype == "i64", f"FAIL: frame_index dtype {dtype}"

    # 7. Test mode scales
    for mode in ["upper", "waist_upper", "full_low_gain", "full"]:
        sf_mode = SafetyFilter(mode=mode)
        scales = sf_mode.group_scales
        print(f"\n  mode={mode}: scales={scales}")

    print("\n" + "=" * 70)
    print("PN-Link v1 pack self-test OK")
    print(f"version=1 topic=pose")
    print(f"joint_pos shape=[5,29]")
    print(f"joint_vel shape=[5,29]")
    print(f"body_quat_w shape=[5,4]")
    print(f"frame_index shape=[5]")
    print("=" * 70)
    return True


# ===================================================================
# CLI
# ===================================================================

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="PN-Link ROS2 /joint_states → SONIC ZMQ Protocol v1 Bridge",
    )

    g = p.add_argument_group("ROS2")
    g.add_argument("--ros-topic", default="/joint_states",
                   help="ROS2 topic for JointState (default: /joint_states)")

    g = p.add_argument_group("ZMQ")
    g.add_argument("--bind", default="tcp://*:5556",
                   help="ZMQ PUB bind address (default: tcp://*:5556)")
    g.add_argument("--topic", default="pose",
                   help="ZMQ topic prefix (default: pose)")
    g.add_argument("--raw-bind", default="",
                   help=("Optional second ZMQ PUB bind for raw/clamped debug poses, "
                         "e.g. tcp://*:5558"))
    g.add_argument("--raw-topic", default="pose_raw",
                   help="ZMQ topic prefix for --raw-bind debug stream (default: pose_raw)")

    g = p.add_argument_group("Publishing")
    g.add_argument("--publish-hz", type=float, default=50.0,
                   help="Target publish frequency in Hz (default: 50)")
    g.add_argument("--chunk-size", type=int, default=5,
                   help="Frames per ZMQ message from rolling publish history (default: 5)")

    g = p.add_argument_group("Mode")
    g.add_argument("--mode", default="upper",
                   choices=["upper", "waist_upper", "full_low_gain", "full"],
                   help="Joint group release mode (default: upper)")

    g = p.add_argument_group("Safety")
    g.add_argument("--lowpass-alpha", type=float, default=0.35,
                   help="Low-pass filter alpha, 0=no filter 1=raw (default: 0.35)")
    g.add_argument("--max-vel-rad-s", type=float, default=8.0,
                   help="Max joint velocity in rad/s (default: 8.0, real-robot: 1.0-2.0)")
    g.add_argument("--max-delta-rad", type=float, default=0.35,
                   help="Max per-step joint delta in rad (default: 0.35)")
    g.add_argument("--ramp-time", type=float, default=2.0,
                   help="Startup ramp duration in seconds (default: 2.0)")
    g.add_argument("--stale-timeout", type=float, default=0.3,
                   help="Stale timeout in seconds (default: 0.3)")

    g = p.add_argument_group("Startup Safe Pose")
    g.add_argument("--safe-q-file", default="",
                   help="JSON safe/measured q0 file: 29-list, joint_pos, JointState, or joint-name mapping")
    g.add_argument("--measured-q-topic", default="",
                   help="Optional robot measured JointState topic used once as safe_q0 before publishing")

    g = p.add_argument_group("Body Quat")
    g.add_argument("--body-quat-source", default="identity",
                   choices=["identity", "pnlink-root"],
                   help="Source for body_quat_w; pnlink-root currently fails fast until root data is wired")

    g = p.add_argument_group("Debug")
    g.add_argument("--dry-run", action="store_true",
                   help="Subscribe and print only, don't publish ZMQ")
    g.add_argument("--print-rate", action="store_true",
                   help="Periodically print subscription and publication rates")
    g.add_argument("--print-joints", action="store_true",
                   help="Print joint names and values on first published frames")
    g.add_argument("--self-test-pack", action="store_true",
                   help="Run offline self-test (no ROS2 required)")

    return p


def main():
    args = build_parser().parse_args()

    if args.publish_hz <= 0.0:
        raise SystemExit("--publish-hz must be > 0")
    if args.chunk_size < 1:
        raise SystemExit("--chunk-size must be >= 1")
    if args.safe_q_file and args.measured_q_topic:
        raise SystemExit("Use only one of --safe-q-file or --measured-q-topic")
    if args.raw_bind and args.raw_bind == args.bind:
        raise SystemExit("--raw-bind must use a different address/port from --bind")

    # Self-test mode: no ROS2 needed
    if args.self_test_pack:
        success = run_self_test()
        sys.exit(0 if success else 1)

    if args.body_quat_source == "pnlink-root":
        raise SystemExit(
            "--body-quat-source pnlink-root is not implemented for this "
            "JointState-only bridge. Use --body-quat-source identity."
        )

    # Live bridge mode: requires ROS2
    _ensure_ros2()
    rclpy.init(args=None)

    bridge = PnlinkRos2V1Bridge(args)

    # Print startup banner
    print("=" * 70)
    print("PN-Link ROS2 → SONIC ZMQ v1 Bridge")
    print("=" * 70)
    print(f"  ROS topic:   {args.ros_topic}")
    print(f"  ZMQ bind:    {args.bind}")
    print(f"  ZMQ topic:   {args.topic}")
    print(f"  Raw bind:    {args.raw_bind or '<disabled>'}")
    print(f"  Raw topic:   {args.raw_topic if args.raw_bind else '<disabled>'}")
    print(f"  Publish Hz:  {args.publish_hz}")
    print(f"  Chunk size:  {args.chunk_size}")
    print(f"  Mode:        {args.mode}")
    print(f"  Dry run:     {args.dry_run}")
    print(f"  Lowpass α:   {args.lowpass_alpha}")
    print(f"  Max vel:     {args.max_vel_rad_s} rad/s")
    print(f"  Max delta:   {args.max_delta_rad} rad")
    print(f"  Ramp time:   {args.ramp_time}s")
    print(f"  Stale tout:  {args.stale_timeout}s")
    print(f"  Safe q file: {args.safe_q_file or '<default>'}")
    print(f"  Measured q:  {args.measured_q_topic or '<disabled>'}")
    print(f"  Body quat:   {args.body_quat_source}")
    print("=" * 70)

    try:
        bridge.spin()
    except KeyboardInterrupt:
        print("\n[pnlink-v1] Bridge stopped by user.")
    except Exception as e:
        # rclpy.executors.ExternalShutdownException is normal on SIGINT/timeout
        cls_name = type(e).__name__
        if "ExternalShutdown" in cls_name or "Shutdown" in cls_name:
            print("\n[pnlink-v1] ROS2 shutdown, bridge exiting.")
        else:
            print(f"\n[pnlink-v1] ERROR: {e}")
            import traceback
            traceback.print_exc()
            sys.exit(1)
    finally:
        bridge.cleanup()


if __name__ == "__main__":
    main()
