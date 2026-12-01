"""Dual-Arm Pick-Carry-Place — object-frame master-slave demo.

Two 6-DOF arms lift one rigid bar, carry it sideways, and set it down.
The closed-chain constraint is enforced by construction: the object pose is
planned (MasterSlaveController), each arm's IK target is derived from the
fixed grip transforms (ClosedChainConstraint). Diagnostics: per-segment
relative-pose error, IK status, and cross-arm/self collision at the goal.

Run: python examples/dual_arm_pick_place.py

Author: Danny Zeng
License: MIT
"""

import numpy as np

from robot_ik import (
    Capsule,
    ClosedChainConstraint,
    CollisionChecker,
    DualArmModel,
    MasterSlaveController,
    check_inter_arm_collision,
    six_dof_articulated,
)


def frame_with_z_axis(pos, z_axis):
    """4x4 transform at `pos` whose z-axis points along `z_axis`."""
    z = np.asarray(z_axis, dtype=float)
    z /= np.linalg.norm(z)
    seed = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    y = np.cross(z, seed)
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, np.asarray(pos, dtype=float)
    return T


def build_arm_checker(arm, q_home, prefix, radius=0.04):
    """One capsule per link: joint-to-joint segment in the link's local frame."""
    checker = CollisionChecker()
    _, Ts = arm.forward_kinematics(q_home, return_all=True)
    for i in range(6):
        # Segment from joint i's frame origin to joint i+1's, expressed in
        # the frame attached to `link{i}` (= frame i+1).
        p_from = (np.linalg.inv(Ts[i + 1]) @ Ts[i])[:3, 3]
        checker.add_link_geometry(
            f"{prefix}/link{i}",
            Capsule(p1=np.asarray(p_from, dtype=float), p2=np.zeros(3), radius=radius),
        )
    return checker


def main():
    # Two identical arms facing each other over a shared workspace.
    T_world_right = np.eye(4)
    T_world_right[:3, 3] = [1.2, 0, 0]
    dual = DualArmModel(
        six_dof_articulated(),
        six_dof_articulated(),
        T_world_left=np.eye(4),
        T_world_right=T_world_right,
    )

    # Bar object grasped on its +/-x faces; each tool points into the object.
    T_obj = np.eye(4)
    T_obj[:3, 3] = [0.6, 0.0, 0.45]
    constraint = ClosedChainConstraint(
        T_obj_grip_left=frame_with_z_axis([-0.15, 0, 0], [1, 0, 0]),
        T_obj_grip_right=frame_with_z_axis([+0.15, 0, 0], [-1, 0, 0]),
    )
    controller = MasterSlaveController(dual, constraint)

    # Collision geometry: capsule per link, built from the grasp (home) pose.
    q_home_L, q_home_R = np.zeros(6), np.zeros(6)
    checker_L = build_arm_checker(dual.arm_left, q_home_L, "left")
    checker_R = build_arm_checker(dual.arm_right, q_home_R, "right")

    # Transfer: lift -> carry sideways -> place down. Heights stay within
    # the arms' feasible envelope (a horizontal-tool grasp above ~0.58 m is
    # unreachable for six_dof_articulated due to wrist-2 limits).
    segments = [
        ("lift", np.array([0.0, 0.0, 0.10])),
        ("carry", np.array([0.0, 0.4, 0.0])),
        ("place", np.array([0.0, 0.0, -0.10])),
    ]

    q_init_L, q_init_R = None, None
    for name, delta in segments:
        T_next = T_obj.copy()
        T_next[:3, 3] += delta
        result = controller.plan_object_transfer(
            T_obj,
            T_next,
            duration=3.0,
            dt=0.05,
            q_start_left=q_init_L,
            q_start_right=q_init_R,
        )
        traj = result.trajectory
        print(
            f"[{name:5s}] ik_success={result.ik_success} "
            f"fails={len(result.ik_fail_indices):3d} "
            f"max_pos_err={result.max_pos_error:.2e} m "
            f"max_rot_err={result.max_rot_error:.2e} rad"
        )
        assert result.ik_success, f"segment '{name}' has IK failures"
        assert result.max_pos_error < 5e-3, f"segment '{name}': closed chain drifted"

        T_obj = T_next
        q_init_L, q_init_R = traj.joint_positions[-1][:6], traj.joint_positions[-1][6:]
        q_final = traj.joint_positions[-1]

    # Collision checks at the final (placed) configuration.
    qL, qR = q_final[:6], q_final[6:]
    tf_L, tf_R = dual.link_transforms(qL, qR)
    inter = check_inter_arm_collision(checker_L, tf_L, checker_R, tf_R)
    self_L = checker_L.check_self_collision(tf_L)
    self_R = checker_R.check_self_collision(tf_R)
    print(f"inter-arm collision: {inter.pair if inter is not None else 'none'}")
    print(f"left self-collision: {self_L.pair if self_L is not None else 'none'}")
    print(f"right self-collision: {self_R.pair if self_R is not None else 'none'}")
    assert inter is None, "arms collide at the placed configuration"
    assert self_L is None and self_R is None, "self-collision at placed configuration"

    print("\nDual-arm transfer complete: closed chain held, no collisions.")


if __name__ == "__main__":
    main()
