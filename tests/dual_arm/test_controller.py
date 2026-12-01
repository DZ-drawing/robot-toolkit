"""Tests for MasterSlaveController — object-frame dual-arm transfer planning.

Author: Danny Zeng
License: MIT
"""

import numpy as np
import pytest

from robot_ik.dual_arm import ClosedChainConstraint, DualArmModel, MasterSlaveController
from robot_ik.ik import six_dof_articulated


def frame_with_z_axis(pos, z_axis):
    """4x4 transform at `pos` whose z-axis points along `z_axis` (Gram-Schmidt)."""
    z = np.asarray(z_axis, dtype=float)
    z = z / np.linalg.norm(z)
    seed = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    y = np.cross(z, seed)
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, np.asarray(pos, dtype=float)
    return T


def rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    T = np.eye(4)
    T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return T


def make_setup():
    """Two articulated arms (right base at x=1.2) + grips derived to be IK-reachable."""
    T_world_left = np.eye(4)
    T_world_right = np.eye(4)
    T_world_right[:3, 3] = [1.2, 0, 0]
    dual = DualArmModel(
        six_dof_articulated(),
        six_dof_articulated(),
        T_world_left=T_world_left,
        T_world_right=T_world_right,
    )

    # Object start pose; grips on the object's +/-x faces, each EE z-axis
    # pointing into the object (left: +x, right: -x) so both arms reach in
    # their natural direction over the object.
    T_world_obj_start = np.eye(4)
    T_world_obj_start[:3, 3] = [0.6, 0.0, 0.45]

    T_obj_grip_left = frame_with_z_axis([-0.15, 0, 0], [1, 0, 0])
    T_obj_grip_right = frame_with_z_axis([+0.15, 0, 0], [-1, 0, 0])
    constraint = ClosedChainConstraint(T_obj_grip_left, T_obj_grip_right)

    controller = MasterSlaveController(dual, constraint)

    # Fixture sanity: the grasp must be reachable before any transfer test runs.
    # Checked through the controller itself (zero-motion transfer).
    probe = controller.plan_object_transfer(T_world_obj_start, T_world_obj_start, duration=0.1)
    assert probe.ik_success, "fixture grasp unreachable for at least one arm"

    return dual, constraint, controller, T_world_obj_start


def test_short_lateral_transfer_succeeds():
    dual, constraint, controller, T_start = make_setup()
    T_goal = T_start.copy()
    T_goal[:3, 3] += [0.0, 0.2, 0.0]

    result = controller.plan_object_transfer(T_start, T_goal, duration=4.0)

    assert result.ik_success
    assert result.ik_fail_indices == []
    n = len(result.trajectory.time_points)
    assert result.trajectory.joint_positions.shape == (n, 12)
    assert result.max_pos_error < 5e-3
    assert result.max_rot_error < 5e-2
    assert np.all(np.isfinite(result.trajectory.joint_velocities))
    assert np.all(np.isfinite(result.trajectory.joint_accelerations))


def test_start_config_matches_fk():
    """Row 0 of the plan reproduces the start EE targets at IK tolerance scale."""
    dual, constraint, controller, T_start = make_setup()
    T_goal = T_start.copy()

    result = controller.plan_object_transfer(T_start, T_goal, duration=0.1)

    q0 = result.trajectory.joint_positions[0]
    T_ee_L, T_ee_R = dual.ee_poses(q0[:6], q0[6:])
    T_L, T_R = constraint.ee_targets(T_start)
    assert np.linalg.norm(T_ee_L[:3, 3] - T_L[:3, 3]) < 2 * controller.position_tol
    assert np.linalg.norm(T_ee_R[:3, 3] - T_R[:3, 3]) < 2 * controller.position_tol


def test_transfer_with_object_rotation():
    """Object yaw rotation: SLERP path stays solvable, chain holds.

    45 deg, not 90 deg: beyond ~66 deg the sideways grasp is kinematically
    infeasible for the default six_dof_articulated (wrist-2 limit), verified
    by exhaustive random-restart IK (0/300 solutions at 75-90 deg).
    """
    dual, constraint, controller, T_start = make_setup()
    T_goal = T_start @ rot_z(np.deg2rad(45))

    result = controller.plan_object_transfer(T_start, T_goal, duration=6.0)

    assert result.ik_success
    assert result.max_pos_error < 5e-3
    assert result.max_rot_error < 5e-2


def test_transfer_to_unreachable_goal_flags_failure():
    """Goal 2 m outside the workspace must be flagged, never silently planned.

    Coarse dt (0.05): the purpose is failure flagging, not path shape; the
    controller suppresses random restarts after consecutive failures so this
    stays fast.
    """
    dual, constraint, controller, T_start = make_setup()
    T_goal = T_start.copy()
    T_goal[:3, 3] += [2.0, 0.0, 0.0]

    result = controller.plan_object_transfer(T_start, T_goal, duration=4.0, dt=0.05)

    assert not result.ik_success
    assert len(result.ik_fail_indices) > 0
    n = len(result.trajectory.time_points)
    assert result.trajectory.joint_positions.shape == (n, 12)
    assert np.all(np.isfinite(result.trajectory.joint_positions))


def test_degenerate_duration():
    """duration <= 0 → ValueError; dt > duration → still yields >= 2 samples."""
    dual, constraint, controller, T_start = make_setup()
    T_goal = T_start.copy()

    with pytest.raises(ValueError):
        controller.plan_object_transfer(T_start, T_goal, duration=0.0)

    result = controller.plan_object_transfer(T_start, T_goal, duration=0.005, dt=0.01)
    assert len(result.trajectory.time_points) >= 2
    assert result.ik_success
