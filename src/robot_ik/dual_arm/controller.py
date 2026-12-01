"""Master-slave controller: object-frame dual-arm transfer planning.

Plans the *object's* Cartesian trajectory in world frame (straight line +
SLERP), derives both arms' end-effector targets from the fixed grip
transforms of a :class:`ClosedChainConstraint`, and solves IK per arm with a
warm start from the previous sample. The closed-chain constraint holds by
construction; it is validated numerically via the relative-pose error metric.

Author: Danny Zeng
License: MIT
"""

from dataclasses import dataclass, field

import numpy as np

from robot_ik.dual_arm.constraint import ClosedChainConstraint
from robot_ik.dual_arm.model import DualArmModel
from robot_ik.trajectory.module import TrajectoryResult, _slerp


@dataclass
class DualArmTrajectoryResult:
    """Planning outcome for a dual-arm object transfer.

    Attributes:
        trajectory: 12-DOF time-sampled trajectory, joints ``[q_left, q_right]``.
        ik_success: True when every sample's IK converged for both arms.
        ik_fail_indices: sample indices where IK failed (config held from
            the previous sample).
        max_pos_error: max relative-pose position error (m) over samples.
        max_rot_error: max relative-pose orientation error (rad) over samples.
    """

    trajectory: TrajectoryResult
    ik_success: bool
    ik_fail_indices: list[int] = field(default_factory=list)
    max_pos_error: float = 0.0
    max_rot_error: float = 0.0


class MasterSlaveController:
    """Plans object transfers executed jointly by two arms (master-slave).

    The object pose is the master trajectory; each arm's IK target is a
    slave derived from the closed-chain constraint.

    Args:
        dual: the two-arm world-frame model.
        constraint: fixed grip transforms + relative-pose error metric.
        position_tol: IK position tolerance (m), also the convergence gate.
        orientation_tol: IK orientation tolerance (rad).
        max_iterations: IK iteration cap per sample.
    """

    def __init__(
        self,
        dual: DualArmModel,
        constraint: ClosedChainConstraint,
        position_tol: float = 1e-4,
        orientation_tol: float = 1e-3,
        max_iterations: int = 200,
        ik_restarts: int = 8,
        random_seed: int = 0,
    ):
        self.dual = dual
        self.constraint = constraint
        self.position_tol = position_tol
        self.orientation_tol = orientation_tol
        self.max_iterations = max_iterations
        self.ik_restarts = ik_restarts
        self._rng = np.random.default_rng(random_seed)

    def _ik_in_base_frame(
        self, arm, T_world_arm, T_ee_world, initial_guess=None, random_retries=True
    ):
        """Solve IK for a world-frame EE target, expressed in the arm's base frame.

        Tries the warm-start/zero guess first, then seeded random restarts
        within joint limits (damped least-squares IK is basin-dependent; a
        reachable grasp can fail from a single seed). ``random_retries=False``
        skips restarts — used while a path is deep in an infeasible region so
        hopeless samples stay cheap while still being attempted and flagged.
        """
        T_ee_base = np.linalg.inv(T_world_arm) @ np.asarray(T_ee_world, dtype=float)
        limits = np.asarray(arm.joint_limits, dtype=float)
        guesses = [initial_guess if initial_guess is not None else np.zeros(6)]
        if random_retries:
            for _ in range(self.ik_restarts):
                guesses.append(self._rng.uniform(limits[:, 0], limits[:, 1]))
        result = (False, np.zeros(6), 0, [])
        for guess in guesses:
            result = arm.ik_solve(
                T_ee_base,
                initial_guess=np.asarray(guess, dtype=float),
                max_iterations=self.max_iterations,
                position_tolerance=self.position_tol,
                orientation_tolerance=self.orientation_tol,
            )
            if result[0]:
                return result
        return result

    def plan_object_transfer(
        self,
        T_world_obj_start: np.ndarray,
        T_world_obj_goal: np.ndarray,
        duration: float,
        dt: float = 0.01,
        q_start_left: np.ndarray | None = None,
        q_start_right: np.ndarray | None = None,
    ) -> DualArmTrajectoryResult:
        """Plan a rigid-object transfer from start pose to goal pose.

        Args:
            T_world_obj_start: 4x4 object pose at grasp (world frame).
            T_world_obj_goal: 4x4 object pose at release (world frame).
            duration: motion duration in seconds (must be > 0).
            dt: sampling step in seconds.
            q_start_left: optional warm-start config for the left arm's
                start-pose IK (e.g. the previous segment's final config).
            q_start_right: optional warm-start config for the right arm.

        Returns:
            DualArmTrajectoryResult with the 12-DOF trajectory and diagnostics.
            On unreachable goals, failed samples hold the previous
            configuration and are listed in ``ik_fail_indices``.
        """
        if duration <= 0:
            raise ValueError(f"duration must be positive, got {duration}")

        T_start = np.asarray(T_world_obj_start, dtype=float)
        T_goal = np.asarray(T_world_obj_goal, dtype=float)
        p_start, R_start = T_start[:3, 3], T_start[:3, :3]
        p_goal, R_goal = T_goal[:3, 3], T_goal[:3, :3]

        n_samples = int(np.ceil(duration / dt)) + 1
        time_points = np.linspace(0.0, duration, n_samples)

        # Solve the grasp configuration first; if the grasp itself is
        # unreachable there is nothing to plan — return a held 2-sample result.
        T_ee_L0, T_ee_R0 = self.constraint.ee_targets(T_start)
        q_left = np.zeros(6) if q_start_left is None else np.asarray(q_start_left, dtype=float)
        q_right = np.zeros(6) if q_start_right is None else np.asarray(q_start_right, dtype=float)
        ok_L, q_left, _, _ = self._ik_in_base_frame(
            self.dual.arm_left, self.dual.T_world_left, T_ee_L0, initial_guess=q_left
        )
        ok_R, q_right, _, _ = self._ik_in_base_frame(
            self.dual.arm_right, self.dual.T_world_right, T_ee_R0, initial_guess=q_right
        )
        if not (ok_L and ok_R):
            return self._held_result(q_left, q_right, duration, dt, fail_indices=[0])

        ik_success = True
        ik_fail_indices: list[int] = []
        max_pos_error = 0.0
        max_rot_error = 0.0
        fail_streak = 0  # consecutive both-arm IK failures (restart suppressor)

        joint_positions = np.zeros((n_samples, 12))
        for k, t in enumerate(time_points):
            tau = t / duration

            # Object pose: linear position + SLERP orientation.
            p_t = p_start + tau * (p_goal - p_start)
            R_t = _slerp(R_start, R_goal, tau)
            T_obj = np.eye(4)
            T_obj[:3, 3] = p_t
            T_obj[:3, :3] = R_t

            T_ee_L, T_ee_R = self.constraint.ee_targets(T_obj)

            ok_L, q_left_k, _, _ = self._ik_in_base_frame(
                self.dual.arm_left,
                self.dual.T_world_left,
                T_ee_L,
                initial_guess=q_left,
                random_retries=fail_streak < 3,
            )
            ok_R, q_right_k, _, _ = self._ik_in_base_frame(
                self.dual.arm_right,
                self.dual.T_world_right,
                T_ee_R,
                initial_guess=q_right,
                random_retries=fail_streak < 3,
            )
            if not (ok_L and ok_R):
                ik_success = False
                fail_streak += 1
                if not ik_fail_indices or ik_fail_indices[-1] != k:
                    ik_fail_indices.append(k)
            else:
                fail_streak = 0
            if ok_L:
                q_left = q_left_k
            if ok_R:
                q_right = q_right_k

            joint_positions[k, :6] = q_left
            joint_positions[k, 6:] = q_right

            # Closed-chain drift from the actual FK solution.
            T_ee_L_act, T_ee_R_act = self.dual.ee_poses(q_left, q_right)
            pos_err, rot_err = self.constraint.relative_pose_error(T_ee_L_act, T_ee_R_act)
            max_pos_error = max(max_pos_error, pos_err)
            max_rot_error = max(max_rot_error, rot_err)

        # Velocities/accelerations via central finite differences (same
        # scheme as trajectory.cartesian_straight_line).
        joint_velocities = np.zeros_like(joint_positions)
        joint_velocities[1:-1] = (joint_positions[2:] - joint_positions[:-2]) / (2 * dt)
        joint_velocities[0] = (joint_positions[1] - joint_positions[0]) / dt
        joint_velocities[-1] = (joint_positions[-1] - joint_positions[-2]) / dt

        joint_accelerations = np.zeros_like(joint_positions)
        joint_accelerations[1:-1] = (joint_velocities[2:] - joint_velocities[:-2]) / (2 * dt)
        joint_accelerations[0] = (joint_velocities[1] - joint_velocities[0]) / dt
        joint_accelerations[-1] = (joint_velocities[-1] - joint_velocities[-2]) / dt

        return DualArmTrajectoryResult(
            trajectory=TrajectoryResult(
                time_points=time_points,
                joint_positions=joint_positions,
                joint_velocities=joint_velocities,
                joint_accelerations=joint_accelerations,
                duration=duration,
            ),
            ik_success=ik_success,
            ik_fail_indices=ik_fail_indices,
            max_pos_error=max_pos_error,
            max_rot_error=max_rot_error,
        )

    def _held_result(
        self,
        q_left: np.ndarray,
        q_right: np.ndarray,
        duration: float,
        dt: float,
        fail_indices: list[int],
    ) -> DualArmTrajectoryResult:
        """Two-sample trajectory holding one configuration (start unreachable)."""
        q12 = np.concatenate([q_left, q_right])
        held = np.vstack([q12, q12])
        time_points = np.linspace(0.0, max(duration, dt), 2)
        return DualArmTrajectoryResult(
            trajectory=TrajectoryResult(
                time_points=time_points,
                joint_positions=held,
                joint_velocities=np.zeros_like(held),
                joint_accelerations=np.zeros_like(held),
                duration=max(duration, dt),
            ),
            ik_success=False,
            ik_fail_indices=fail_indices,
            max_pos_error=0.0,
            max_rot_error=0.0,
        )
