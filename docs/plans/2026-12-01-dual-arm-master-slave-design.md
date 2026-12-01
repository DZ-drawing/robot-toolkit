# Dual-Arm Coordination — Object-Frame Master-Slave (Approach A)

Date: 2026-12-01 | Status: Approved (approach A selected; approach C parked)
Phase: 16 (first increment) | Roadmap: ROADMAP.md "Phase 16 — Dual-Arm Coordination Framework"

## Problem

Two 6-DOF arms holding one rigid object form a closed kinematic chain. The
relative pose between the two end-effectors is fixed by the object geometry;
if each arm plans independently, grips drift and internal forces appear.
Goal: plan a pick-carry-place transfer where both arms hold one object and
the closed-chain constraint is satisfied along the whole path.

## Chosen approach: A — object-frame planning (master-slave)

Plan the *object's* 6-DOF Cartesian trajectory in world frame (straight line
+ SLERP). At each sample, derive both EE targets from the object pose and the
fixed grip transforms, then IK each arm independently (warm start from the
previous sample). The closed-chain constraint is satisfied *by construction*;
it is validated numerically via the relative-pose error metric.

Rejected for now:
- **B** joint-space 12-DOF RRT* with constraint projection — needs 12-DOF
  collision + projection machinery; poor fit for "one object" framing.
- **C** velocity-level constrained optimization (J_rel = [J_L, -J_R], QP) —
  the general framework and the natural home for force distribution.
  **Parked for the next fork** (follow-up: grasp matrix, internal/external
  force split, hybrid position-force).

## Non-goals (this increment)

- No force distribution / grasp matrix (needs C).
- No 12-DOF path planning (RRT* stays single-arm).
- No real-time control loop; this is trajectory *planning*.
- No change to `RobotModel` (stays 6-DOF); dual arm = two instances.

## Conventions

- `T_AB` maps coordinates in frame B to frame A (pose of B expressed in A).
- `T_obj_grip_*` = pose of each gripper frame **in the object frame** (fixed
  at grasp time). World EE target: `T_world_ee = T_world_obj @ T_obj_grip`.
- Constant relative transform: `T_rel = inv(T_obj_grip_L) @ T_obj_grip_R`.
- Joint vector convention: `[q_left(6), q_right(6)]` → 12-DOF arrays.

## Modules

| File | Responsibility |
|------|----------------|
| `src/robot_ik/dual_arm/model.py` | `DualArmModel`: two arms + world placement; world-frame EE poses and per-link transforms |
| `src/robot_ik/dual_arm/constraint.py` | `ClosedChainConstraint`: EE targets from object pose; relative-pose error metric |
| `src/robot_ik/dual_arm/controller.py` | `MasterSlaveController.plan_object_transfer`: object start→goal → synchronized 12-DOF `TrajectoryResult` + IK/constraint diagnostics |
| `src/robot_ik/dual_arm/collision.py` | `check_inter_arm_collision`: cross-arm pair checks over two per-arm `CollisionChecker`s (+ public `CollisionChecker.check_pair`) |
| `examples/dual_arm_pick_place.py` | rewritten to actually run using the above |

## Validation metric

Along the planned path, recompute `inv(T_eeL_world) @ T_eeR_world` from FK of
the IK solutions and compare to `T_rel`: max position error (m) and max
orientation error (rad). Acceptance: stays at IK-tolerance scale (< 5e-3)
on reachable transfers; unreachable goals must be *flagged*, never silent.

## Reuse

- `RobotModel.ik_solve` / `forward_kinematics` / `compute_jacobian` — per arm.
- `TrajectoryResult` is dof-agnostic → stores the 12-DOF result directly.
- `_slerp` from `trajectory.module` for object orientation interpolation.
- `CollisionChecker` primitives + GJK/EPA mesh dispatch via `check_pair`.
