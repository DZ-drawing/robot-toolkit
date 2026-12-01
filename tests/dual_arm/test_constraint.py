"""Tests for ClosedChainConstraint — grip math + relative-pose error metric.

Author: Danny Zeng
License: MIT
"""

import numpy as np

from robot_ik.dual_arm import ClosedChainConstraint


def rot_z(angle):
    """4x4 homogeneous rotation about z."""
    c, s = np.cos(angle), np.sin(angle)
    T = np.eye(4)
    T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return T


def translation(xyz):
    T = np.eye(4)
    T[:3, 3] = xyz
    return T


def make_constraint():
    """Grips on opposite faces of the object (left at -x face, right at +x)."""
    return ClosedChainConstraint(
        T_obj_grip_left=translation([-0.15, 0, 0]),
        T_obj_grip_right=translation([+0.15, 0, 0]),
    )


def test_ee_targets_compose_object_pose():
    """ee_targets must return exactly T_world_obj @ T_obj_grip_* for both arms.

    Pins the grip convention: T_obj_grip is the gripper pose IN the object
    frame (Review Focus 2).
    """
    constraint = make_constraint()
    T_world_obj = translation([0.6, 0.0, 0.45]) @ rot_z(0.3)

    T_ee_L, T_ee_R = constraint.ee_targets(T_world_obj)

    assert np.allclose(T_ee_L, T_world_obj @ constraint.T_obj_grip_left)
    assert np.allclose(T_ee_R, T_world_obj @ constraint.T_obj_grip_right)


def test_T_rel_is_left_to_right_relative_transform():
    """T_rel = inv(T_obj_grip_left) @ T_obj_grip_right; grips 0.3 m apart."""
    constraint = make_constraint()
    assert np.allclose(constraint.T_rel[:3, 3], [0.3, 0, 0])
    assert np.allclose(constraint.T_rel[:3, :3], np.eye(3))


def test_relative_pose_error_zero_for_consistent_poses():
    """EE poses satisfying the closed chain exactly give (0, 0)."""
    constraint = make_constraint()
    rng = np.random.default_rng(2)
    T_ee_L = translation(rng.uniform(-1, 1, 3)) @ rot_z(rng.uniform(-np.pi, np.pi))
    T_ee_R = T_ee_L @ constraint.T_rel

    pos_err, rot_err = constraint.relative_pose_error(T_ee_L, T_ee_R)
    assert pos_err < 1e-12
    assert rot_err < 1e-12


def test_relative_pose_error_detects_perturbation():
    """1 cm grip slip → 0.01 m; 0.1 rad twist → 0.1 rad."""
    constraint = make_constraint()
    T_ee_L = translation([0.5, 0.1, 0.4])
    T_ee_R_consistent = T_ee_L @ constraint.T_rel

    pos_err, rot_err = constraint.relative_pose_error(
        T_ee_L, T_ee_R_consistent @ translation([0.01, 0, 0])
    )
    assert abs(pos_err - 0.01) < 1e-9
    assert rot_err < 1e-9

    dR = np.eye(4)
    dR[:3, :3] = rot_z(0.1)[:3, :3]
    pos_err, rot_err = constraint.relative_pose_error(T_ee_L, T_ee_R_consistent @ dR)
    # A local-frame rotation of the right EE conjugates to
    # T_rel @ dR @ inv(T_rel): rotation angle is invariant; the position part
    # is ||t - R t|| with t = T_rel translation (grips 0.3 m apart).
    t = constraint.T_rel[:3, 3]
    R = dR[:3, :3]
    expected_pos = float(np.linalg.norm(t - R @ t))
    assert np.isclose(pos_err, expected_pos)
    assert abs(rot_err - 0.1) < 1e-9
