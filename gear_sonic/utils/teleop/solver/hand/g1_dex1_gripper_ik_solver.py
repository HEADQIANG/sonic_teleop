"""IK solver that maps thumb-to-finger distance to Dex1 gripper joint targets.

Computes a 1-DOF gripper command from thumb-to-fingertip distance,
with low-pass filtering for smooth control. Dex1 has two physical slide
joints, so the filtered command is mirrored into both joints.
"""

import numpy as np

from gear_sonic.utils.teleop.solver.solver import Solver


class G1Dex1GripperInverseKinematicsSolver(Solver):
    def __init__(self, side: str) -> None:
        self.side = "L" if side.lower() == "left" else "R"

        # Match the Unitree Dex1 prismatic range: negative q is the closed
        # end, positive q opens the opposing slide fingers.
        self.open_q = 0.0245
        self.close_q = -0.02

        # Distance thresholds for mapping thumb-index distance to gripper command
        self.open_dist = 0.10   # Distance >= 0.10m -> fully open
        self.close_dist = 0.025 # Distance <= 0.025m -> fully closed

        # Close quickly for grasp retention, open more slowly to avoid dropping
        # objects on small controller-value glitches.
        self.close_alpha = 0.80
        self.open_alpha = 0.25
        self.filtered_q = self.open_q

    def register_robot(self, robot):
        pass

    def __call__(self, finger_data) -> np.ndarray:
        # Extract fingertip positions from VR hand tracking data
        fingertips = finger_data["position"]
        positions = np.array([finger[:3, 3] for finger in fingertips])
        positions = np.reshape(positions, (-1, 3))

        # Fingertip positions: thumb=4, index=9, middle=14, ring=19, pinky=24.
        # Pico trigger fake data currently moves the middle fingertip, so use
        # the closest non-thumb fingertip rather than hard-coding index only.
        thumb_tip = positions[4]
        finger_tips = positions[[9, 14, 19, 24]]

        dist = np.min(np.linalg.norm(finger_tips - thumb_tip, axis=1))

        # Map distance to gripper command
        # dist >= open_dist -> open_q (0.0245)
        # dist <= close_dist -> close_q (-0.02)
        ratio = np.clip(
            (dist - self.close_dist) / (self.open_dist - self.close_dist),
            0.0,
            1.0,
        )
        q = self.close_q + ratio * (self.open_q - self.close_q)

        alpha = self.close_alpha if q < self.filtered_q else self.open_alpha
        self.filtered_q = alpha * q + (1.0 - alpha) * self.filtered_q

        return np.array([self.filtered_q, self.filtered_q])
