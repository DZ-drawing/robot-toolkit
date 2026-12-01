# Dual-Arm Master-Slave Coordination Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Plan a dual-arm pick-carry-place transfer where two 6-DOF arms hold one rigid object and the closed-chain constraint holds along the whole path.

**Architecture:** Object-frame master-slave (design: `docs/plans/2026-12-01-dual-arm-master-slave-design.md`). Plan the object pose in world frame (line + SLERP), derive per-arm EE targets from fixed grip transforms, IK each arm with warm start, store a 12-DOF `TrajectoryResult`, and validate the closed chain via the relative-pose error metric.

**Tech Stack:** numpy + existing `robot_ik` modules (ik, trajectory, collision). No new dependencies.

**Spec:** `docs/plans/2026-12-01-dual-arm-master-slave-design.md`

## Global Constraints

- Python 3.10+; numpy only; no new dependencies.
- No modification to `RobotModel` (stays 6-DOF); dual arm = two instances.
- Transform convention `T_AB`: maps frame-B coordinates to frame A; `T_obj_grip` = gripper pose **in object frame**.
- Joint order in combined arrays: `[q_left(0:6), q_right(6:12)]`.
- Style: black + ruff clean; MIT header (`Author: Danny Zeng` / `License: MIT`) on new source files, matching existing modules.
- All new tests must run headless (no meshcat/matplotlib required).
- `pytest tests/ -v` must stay fully green after every task.

## Review Focus

1. **IK failure mid-path (unreachable goal):** expect explicit `ik_success=False` + failed sample indices, previous config held, no silent garbage — pinned by `test_transfer_to_unreachable_goal_flags_failure` (Task 3).
2. **Grip-convention mix-up (`T_ee_obj` vs `T_obj_ee`):** expect `ee_targets` to compose `T_world_obj @ T_obj_grip` exactly — pinned by `test_ee_targets_compose_object_pose` (Task 2).
3. **Degenerate timing (`dt >= duration`, `duration <= 0`):** expect a clean ≥2-sample result or a `ValueError` on non-positive duration — pinned by `test_degenerate_duration` (Task 3).
4. **Link-geometry pose offsets in cross-arm checks:** expect the same `T_link @ geom.pose` composition as single-arm self-collision — pinned by `test_inter_arm_collision_with_offset_pose` (Task 4).
5. **Object rotation during transfer (SLERP path):** expect a 90° yaw transfer to still solve with bounded relative error — pinned by `test_transfer_with_object_rotation` (Task 3).

---

### Task 1: `DualArmModel` — world-frame two-arm model

**Files:**
- Create: `src/robot_ik/dual_arm/__init__.py`, `src/robot_ik/dual_arm/model.py`
- Modify: `src/robot_ik/__init__.py` (export `DualArmModel`)
- Test: `tests/dual_arm/test_model.py`

**Interfaces:**
- Consumes: `RobotModel` (`forward_kinematics(q, return_all=True)` returns `(T, transforms)` where `transforms[k]` = pose after k joints, `k=0..6`).
- Produces: `DualArmModel(arm_left, arm_right, T_world_left=None, T_world_right=None)`; methods `ee_poses(q_left, q_right) -> (4x4, 4x4)` (world EE poses); `link_transforms(q_left, q_right) -> (dict, dict)` with keys `"left/link{i}"` / `"right/link{i}"` for `i=0..5`, value = world transform of frame after joint i (`transforms[i+1]` composed with `T_world_arm`). Default base transforms = identity.

- [ ] **Step 1: Write failing tests** — `tests/dual_arm/test_model.py`:
  - `test_ee_poses_compose_world_placement`: left arm at identity, right arm base translated `[1.2, 0, 0]`; `ee_poses(np.zeros(6), np.zeros(6))` left equals `arm_left.forward_kinematics(zeros)`, right equals `T_world_right @ arm_right.forward_kinematics(zeros)` (`np.allclose`).
  - `test_link_transforms_keys_and_frames`: dicts contain exactly `left/link0..5` and `right/link0..5`; `link_transforms(...)["left/link2"]` equals `T_world_left @ transforms[3]` from `forward_kinematics(q, return_all=True)`.
- [ ] **Step 2: Run** `pytest tests/dual_arm/test_model.py -v` → FAIL (module missing).
- [ ] **Step 3: Implement** `DualArmModel` in `src/robot_ik/dual_arm/model.py` (store both arms + base 4×4s, compose in the two methods; MIT header).
- [ ] **Step 4: Run** `pytest tests/dual_arm/test_model.py -v` → PASS.
- [ ] **Step 5: Export** `DualArmModel` from `src/robot_ik/__init__.py` (+ `__all__`), run `pytest tests/ -q` → green, commit `feat(dual-arm): DualArmModel world-frame two-arm model`.

### Task 2: `ClosedChainConstraint` — grip math + error metric

**Files:**
- Create: `src/robot_ik/dual_arm/constraint.py`
- Modify: `src/robot_ik/__init__.py` (export `ClosedChainConstraint`)
- Test: `tests/dual_arm/test_constraint.py`

**Interfaces:**
- Consumes: numpy only.
- Produces: `ClosedChainConstraint(T_obj_grip_left, T_obj_grip_right)`; attribute `T_rel = inv(T_obj_grip_left) @ T_obj_grip_right`; `ee_targets(T_world_obj) -> (T_eeL_world, T_eeR_world)`; `relative_pose_error(T_ee_left, T_ee_right) -> (pos_err_m: float, rot_err_rad: float)` where pos = `||t_err||`, rot = axis-angle norm between `inv(T_eeL) @ T_eeR` and `T_rel` (reuse the trace/axis-angle math style of `ik/solver.py`).

- [ ] **Step 1: Write failing tests** — `tests/dual_arm/test_constraint.py`:
  - `test_ee_targets_compose_object_pose` (Review Focus 2): pure translations; `ee_targets(T)` returns exactly `T @ T_obj_grip_*` for both arms.
  - `test_T_rel_is_left_to_right_relative_transform`: with grips `[-0.15,0,0]` / `[+0.15,0,0]`, `T_rel[:3,3] == [0.3, 0, 0]`.
  - `test_relative_pose_error_zero_for_consistent_poses`: pick any `T_eeL`, set `T_eeR = T_eeL @ T_rel` → `(0, 0)` within 1e-12.
  - `test_relative_pose_error_detects_perturbation`: `T_eeR` translated `[0.01,0,0]` → pos err ≈ 0.01; pure 0.1 rad z-rotation → rot err ≈ 0.1.
- [ ] **Step 2: Run** `pytest tests/dual_arm/test_constraint.py -v` → FAIL.
- [ ] **Step 3: Implement** `ClosedChainConstraint` (MIT header).
- [ ] **Step 4: Run** → PASS; export; `pytest tests/ -q` green; commit `feat(dual-arm): ClosedChainConstraint grip math + relative-pose error metric`.

### Task 3: `MasterSlaveController` — object-frame transfer planning

**Files:**
- Create: `src/robot_ik/dual_arm/controller.py`
- Modify: `src/robot_ik/__init__.py` (export `MasterSlaveController`, `DualArmTrajectoryResult`)
- Test: `tests/dual_arm/test_controller.py`

**Interfaces:**
- Consumes: `DualArmModel`, `ClosedChainConstraint`, `RobotModel.ik_solve(T, initial_guess, max_iterations, position_tolerance, orientation_tolerance)`, `_slerp(R_start, R_target, tau)` from `robot_ik.trajectory.module`, `TrajectoryResult`.
- Produces:
  - `DualArmTrajectoryResult(trajectory: TrajectoryResult, ik_success: bool, ik_fail_indices: list[int], max_pos_error: float, max_rot_error: float)`
  - `MasterSlaveController(dual, constraint, position_tol=1e-4, orientation_tol=1e-3, max_iterations=200)`
  - `.plan_object_transfer(T_world_obj_start, T_world_obj_goal, duration, dt=0.01) -> DualArmTrajectoryResult`
- Behavior: `duration <= 0` → `ValueError`; `n_samples = ceil(duration/dt)+1`; per-sample object pose = line interp + `_slerp`; EE targets via `constraint.ee_targets`; per-arm IK warm-started from previous sample's q; on IK failure hold previous q, record sample index; relative error recomputed from FK each sample; velocities/accelerations by central finite differences (same scheme as `cartesian_straight_line`). Start configs: IK at start pose from zero guess; if start IK fails, return result with `ik_success=False`, `ik_fail_indices=[0]`, 2-sample held trajectory.

- [ ] **Step 1: Write failing tests** — `tests/dual_arm/test_controller.py`. Shared fixture: two `six_dof_articulated()` arms, right base at `[1.2, 0, 0]`; object start pose = `translation([0.6, 0, 0.45])`; **derive grips from real IK**: for each arm solve IK for a grasp target `T_obj_grip_L = translation([-0.15,0,0]) with EE z-axis pointing +x`, `T_obj_grip_R = translation([+0.15,0,0])` with EE z-axis pointing −x (build these 4×4s explicitly in the fixture); assert start IK succeeds (fixture sanity), then build constraint. Tests:
  - `test_short_lateral_transfer_succeeds`: goal = start + `[0, 0.2, 0]`, duration 4 s → `ik_success` True; `trajectory.joint_positions.shape == (N, 12)`; `max_pos_error < 5e-3`; `max_rot_error < 5e-2`; all velocities/accelerations finite.
  - `test_start_config_matches_fk` (Review Focus 2 corollary): row 0 FK of `[qL0|qR0]` reproduces `constraint.ee_targets(start)` within `position_tol`.
  - `test_transfer_with_object_rotation` (Review Focus 5): goal = start with 90° z-yaw, duration 6 s → success, errors bounded as above.
  - `test_transfer_to_unreachable_goal_flags_failure` (Review Focus 1): goal = start + `[2.0, 0, 0]` → `ik_success` False, `len(ik_fail_indices) > 0`, trajectory still `(N, 12)` finite.
  - `test_degenerate_duration` (Review Focus 3): `duration=0` → `ValueError`; `duration=0.005, dt=0.01` → runs, ≥2 samples.
- [ ] **Step 2: Run** `pytest tests/dual_arm/test_controller.py -v` → FAIL.
- [ ] **Step 3: Implement** `controller.py` (MIT header). Algorithm note: object orientation start→goal via `_slerp(R_s, R_g, tau)`; per-sample `T_obj = (p_t, R_t)`; store per-arm previous q (init None → zero guess).
- [ ] **Step 4: Run** → PASS (if a fixture grasp is unreachable, adjust grasp orientation, not tolerances); export; `pytest tests/ -q` green; commit `feat(dual-arm): MasterSlaveController object-frame transfer planning`.

### Task 4: Cross-arm collision checking

**Files:**
- Create: `src/robot_ik/dual_arm/collision.py`
- Modify: `src/robot_ik/collision/module.py` (add public `CollisionChecker.check_pair`)
- Modify: `src/robot_ik/__init__.py` (export `check_inter_arm_collision`)
- Test: `tests/dual_arm/test_collision.py`

**Interfaces:**
- Consumes: `CollisionChecker` (`link_geometries`, `_check_geometry_collision`), `CollisionResult`, `DualArmModel.link_transforms` output dicts.
- Produces: `CollisionChecker.check_pair(g1, g2) -> CollisionResult` (public wrapper); `check_inter_arm_collision(checker_left, transforms_left, checker_right, transforms_right) -> CollisionResult | None` — checks every left-geometry × right-geometry pair (no adjacency skip), `result.pair = ("left/<link>", "right/<link>")`, returns first hit else `None`.

- [ ] **Step 1: Write failing tests** — `tests/dual_arm/test_collision.py`:
  - `test_inter_arm_collision_detected`: two checkers, one Sphere(r=0.1) each at `left/link0` / `right/link0`, identical world transforms → result with `is_colliding` True and pair names `("left/link0", "right/link0")`.
  - `test_inter_arm_clear_when_separated`: right transforms translated `[1.0,0,0]` → `None`.
  - `test_inter_arm_collision_with_offset_pose` (Review Focus 4): sphere geometry with `pose` translation `[0.3,0,0]` colliding only after transform composition → detected; the same pair with `pose` offset pointing away → clear.
  - `test_check_pair_direct`: `check_pair(sphere_a, sphere_b)` overlapping → True, separated → False.
- [ ] **Step 2: Run** `pytest tests/dual_arm/test_collision.py -v` → FAIL.
- [ ] **Step 3: Implement** `check_pair` in `collision/module.py` + `check_inter_arm_collision` in `dual_arm/collision.py` (MIT header).
- [ ] **Step 4: Run** → PASS; run `pytest tests/collision -q` (no regression); export; commit `feat(dual-arm): cross-arm collision checking`.

### Task 5: Rewrite the dual-arm example so it runs

**Files:**
- Rewrite: `examples/dual_arm_pick_place.py`
- Test: none new (verified by executing it)

**Interfaces:**
- Consumes: everything from Tasks 1–4 (exact signatures above).
- Produces: runnable demo printing per-segment `max_pos_error`/`max_rot_error`, `ik_success`, and inter-arm collision status; exit code 0.

- [ ] **Step 1: Rewrite** `examples/dual_arm_pick_place.py`: two arms (right base `[1.2,0,0]`), grips derived as in Task 3 fixture; object transfer = 3 segments (pick lift `[0,0,0.15]`, carry `[0,0.4,0.1]` relative, place down `-[0,0,0.25]`-ish chosen reachable), each via `MasterSlaveController.plan_object_transfer`; capsule link geometry per arm (axis between consecutive FK frame origins, r≈0.04) in per-arm checkers; after each segment print diagnostics; run inter-arm + per-arm self collision at the final config. Keep ≤ ~140 lines, headless, MIT header. Delete the stale `base_tf` / `forward_kinematics_all` code and the TODO block (its items are now implemented or parked in the design doc).
- [ ] **Step 2: Run** `python examples/dual_arm_pick_place.py` → exits 0, all segments `ik_success=True`, no inter-arm collision (adjust waypoints, not tolerances, if not).
- [ ] **Step 3: Commit** `feat(examples): runnable dual-arm pick-carry-place demo via MasterSlaveController`.

### Task 6: Docs, roadmap, full verification

**Files:**
- Modify: `ROADMAP.md` (Phase 16: tick `MasterSlaveController` + `ClosedChainConstraint`; note approach-C parked with link to design doc), `README.md` (one feature bullet: dual-arm coordination), link design doc from `docs/plans/` (already in repo tree).
- Test: full suite.

- [ ] **Step 1: Update** ROADMAP.md + README.md (minimal diffs, matching existing table style).
- [ ] **Step 2: Full verify**: `pytest tests/ -v` all green; `black --check src tests examples` and `ruff check src tests examples` clean (fix if not); `python examples/dual_arm_pick_place.py` exit 0.
- [ ] **Step 3: Commit** `docs: dual-arm Phase 16 progress — master-slave increment complete`.
