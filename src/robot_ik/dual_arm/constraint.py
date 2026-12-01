"""Closed-chain constraint for dual-arm object holding.

When both grippers hold one rigid object, the relative pose between the two
end-effectors is fixed by the object geometry. This class stores the fixed
grip transforms (gripper poses in the object frame), derives per-arm EE
targets from an object pose, and measures how far a pair of actual EE poses
violates the closed chain.

Transform convention: ``T_AB`` maps coordinates in frame B to frame A.
``T_obj_grip_*`` is the gripper pose **in the object frame**; world EE
target ``T_world_ee = T_world_obj @ T_obj_grip``.

Author: Danny Zeng
License: MIT
"""

import numpy as np


class ClosedChainConstraint:
    """Fixed relative pose between the two grippers through a shared object.

    Args:
        T_obj_grip_left: 4x4 pose of the left gripper frame in the object
            frame (fixed at grasp time).
        T_obj_grip_right: 4x4 pose of the right gripper frame in the object
            frame (fixed at grasp time).

    Attributes:
        T_obj_grip_left: left grip transform (copy).
        T_obj_grip_right: right grip transform (copy).
        T_rel: constant left-EE → right-EE transform
            ``inv(T_obj_grip_left) @ T_obj_grip_right``.
    """

    def __init__(self, T_obj_grip_left: np.ndarray, T_obj_grip_right: np.ndarray):
        self.T_obj_grip_left = np.asarray(T_obj_grip_left, dtype=float).copy()
        self.T_obj_grip_right = np.asarray(T_obj_grip_right, dtype=float).copy()
        self.T_rel = np.linalg.inv(self.T_obj_grip_left) @ self.T_obj_grip_right

    def ee_targets(self, T_world_obj: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """World-frame EE target poses for both arms at a given object pose.

        Args:
            T_world_obj: 4x4 object pose in world frame.

        Returns:
            (T_ee_left, T_ee_right): two 4x4 world-frame EE targets.
        """
        T_world_obj = np.asarray(T_world_obj, dtype=float)
        T_ee_left = T_world_obj @ self.T_obj_grip_left
        T_ee_right = T_world_obj @ self.T_obj_grip_right
        return T_ee_left, T_ee_right

    def relative_pose_error(
        self, T_ee_left: np.ndarray, T_ee_right: np.ndarray
    ) -> tuple[float, float]:
        """How far two actual EE poses are from satisfying the closed chain.

        Computes ``E = inv(T_ee_left) @ T_ee_right`` and compares against the
        constant ``T_rel``.

        Args:
            T_ee_left: 4x4 actual left EE pose (world frame).
            T_ee_right: 4x4 actual right EE pose (world frame).

        Returns:
            (pos_err, rot_err): position error norm in meters, orientation
            error norm (axis-angle) in radians.
        """
        E_actual = np.linalg.inv(np.asarray(T_ee_left, dtype=float)) @ np.asarray(
            T_ee_right, dtype=float
        )
        E_err = E_actual @ np.linalg.inv(self.T_rel)

        pos_err = float(np.linalg.norm(E_err[:3, 3]))

        R = E_err[:3, :3]
        cos_theta = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
        theta = float(np.arccos(cos_theta))
        if theta < 1e-10:
            rot_err = 0.0
        else:
            axis = np.array(
                [
                    R[2, 1] - R[1, 2],
                    R[0, 2] - R[2, 0],
                    R[1, 0] - R[0, 1],
                ]
            ) / (2.0 * np.sin(theta))
            rot_err = float(theta * np.linalg.norm(axis))

        return pos_err, rot_err
