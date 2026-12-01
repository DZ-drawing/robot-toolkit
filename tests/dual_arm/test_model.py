"""Tests for DualArmModel — world-frame two-arm model.

Author: Danny Zeng
License: MIT
"""

import numpy as np

from robot_ik.dual_arm import DualArmModel
from robot_ik.ik import six_dof_articulated


def make_dual(T_world_right=None):
    arm_left = six_dof_articulated()
    arm_right = six_dof_articulated()
    return DualArmModel(
        arm_left,
        arm_right,
        T_world_left=np.eye(4),
        T_world_right=T_world_right,
    )


def test_ee_poses_compose_world_placement():
    """World EE pose = T_world_arm @ arm FK (right arm base shifted +1.2 m in x)."""
    T_world_right = np.eye(4)
    T_world_right[:3, 3] = [1.2, 0, 0]
    dual = make_dual(T_world_right)
    q = np.zeros(6)
    T_ee_L, T_ee_R = dual.ee_poses(q, q)

    T_left_expected = dual.arm_left.forward_kinematics(q)
    T_right_expected = T_world_right @ dual.arm_right.forward_kinematics(q)
    assert np.allclose(T_ee_L, T_left_expected)
    assert np.allclose(T_ee_R, T_right_expected)


def test_default_base_transforms_are_identity():
    """Default world placement is the identity for both arms (plan Interfaces)."""
    dual = make_dual()
    q = np.random.default_rng(0).uniform(-0.5, 0.5, 6)
    T_ee_L, T_ee_R = dual.ee_poses(q, q)
    assert np.allclose(T_ee_L, dual.arm_left.forward_kinematics(q))
    assert np.allclose(T_ee_R, dual.arm_right.forward_kinematics(q))


def test_link_transforms_keys_and_frames():
    """Keys are left/link0..5 + right/link0..5; value = T_world_arm @ Ts[i+1]."""
    T_world_right = np.eye(4)
    T_world_right[:3, 3] = [1.2, 0, 0]
    dual = make_dual(T_world_right)
    q = np.random.default_rng(1).uniform(-0.3, 0.3, 6)
    tf_left, tf_right = dual.link_transforms(q, q)

    assert set(tf_left) == {f"left/link{i}" for i in range(6)}
    assert set(tf_right) == {f"right/link{i}" for i in range(6)}

    _, transforms = dual.arm_left.forward_kinematics(q, return_all=True)
    for i in range(6):
        assert np.allclose(tf_left[f"left/link{i}"], transforms[i + 1])
        assert np.allclose(
            tf_right[f"right/link{i}"],
            T_world_right @ transforms[i + 1],
        )
