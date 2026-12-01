"""Dual-arm world-frame model.

Places two 6-DOF ``RobotModel`` instances in one common world frame and
exposes world-frame end-effector poses and per-link transforms — the shared
geometry every dual-arm module (constraint, controller, collision) consumes.

Author: Danny Zeng
License: MIT
"""

import numpy as np

from robot_ik.ik.solver import RobotModel


class DualArmModel:
    """Two 6-DOF arms placed in one world frame.

    Joint-vector convention across all dual-arm modules:
    ``[q_left (6,), q_right (6,)]``.

    Args:
        arm_left: Left arm model.
        arm_right: Right arm model.
        T_world_left: 4x4 pose of the left arm's base in world frame
            (default: identity).
        T_world_right: 4x4 pose of the right arm's base in world frame
            (default: identity).
    """

    def __init__(
        self,
        arm_left: RobotModel,
        arm_right: RobotModel,
        T_world_left: np.ndarray | None = None,
        T_world_right: np.ndarray | None = None,
    ):
        self.arm_left = arm_left
        self.arm_right = arm_right
        self.T_world_left = (
            np.eye(4) if T_world_left is None else np.asarray(T_world_left, dtype=float).copy()
        )
        self.T_world_right = (
            np.eye(4) if T_world_right is None else np.asarray(T_world_right, dtype=float).copy()
        )

    def ee_poses(self, q_left: np.ndarray, q_right: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """World-frame end-effector poses of both arms.

        Returns:
            (T_ee_left, T_ee_right): two 4x4 homogeneous transforms.
        """
        T_ee_left = self.T_world_left @ self.arm_left.forward_kinematics(q_left)
        T_ee_right = self.T_world_right @ self.arm_right.forward_kinematics(q_right)
        return T_ee_left, T_ee_right

    def link_transforms(
        self, q_left: np.ndarray, q_right: np.ndarray
    ) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray]]:
        """World-frame transforms of every link frame, for collision checking.

        ``link{i}`` is the frame after joint ``i`` (forward-kinematics frame
        ``i + 1``). Keys are ``"left/link{i}"`` / ``"right/link{i}"`` so both
        arms can share naming-free geometry dictionaries.

        Returns:
            (transforms_left, transforms_right): dicts of 4x4 transforms.
        """
        _, Ts_left = self.arm_left.forward_kinematics(q_left, return_all=True)
        _, Ts_right = self.arm_right.forward_kinematics(q_right, return_all=True)
        transforms_left = {
            f"left/link{i}": self.T_world_left @ Ts_left[i + 1]
            for i in range(len(self.arm_left.dh_params))
        }
        transforms_right = {
            f"right/link{i}": self.T_world_right @ Ts_right[i + 1]
            for i in range(len(self.arm_right.dh_params))
        }
        return transforms_left, transforms_right
