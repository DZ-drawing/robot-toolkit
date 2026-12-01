"""Tests for cross-arm collision checking.

Author: Danny Zeng
License: MIT
"""

import numpy as np

from robot_ik.collision import CollisionChecker, Sphere
from robot_ik.dual_arm import check_inter_arm_collision


def make_checker(link_name, offset=None):
    """Checker with one 0.1 m sphere on `link_name`, optional pose offset."""
    checker = CollisionChecker()
    sphere = Sphere(radius=0.1)
    if offset is not None:
        sphere.pose = sphere.pose.copy()
        sphere.pose[:3, 3] = offset
    checker.add_link_geometry(link_name, sphere)
    return checker


def test_inter_arm_collision_detected():
    checker_left = make_checker("left/link0")
    checker_right = make_checker("right/link0")
    T = np.eye(4)

    result = check_inter_arm_collision(
        checker_left, {"left/link0": T}, checker_right, {"right/link0": T}
    )

    assert result is not None
    assert result.is_colliding
    assert result.pair == ("left/link0", "right/link0")


def test_inter_arm_clear_when_separated():
    checker_left = make_checker("left/link0")
    checker_right = make_checker("right/link0")
    T_right = np.eye(4)
    T_right[:3, 3] = [1.0, 0, 0]

    result = check_inter_arm_collision(
        checker_left, {"left/link0": np.eye(4)}, checker_right, {"right/link0": T_right}
    )

    assert result is None


def test_inter_arm_collision_with_offset_pose():
    """Geometry pose offset composes as T_link @ geom.pose (same as self-collision)."""
    checker_left = make_checker("left/link0")
    checker_right = make_checker("right/link0", offset=[0.3, 0, 0])
    T_right = np.eye(4)
    T_right[:3, 3] = [-0.15, 0, 0]  # +0.3 offset puts right sphere center at 0.15

    result = check_inter_arm_collision(
        checker_left, {"left/link0": np.eye(4)}, checker_right, {"right/link0": T_right}
    )
    assert result is not None
    assert result.is_colliding

    # Same link placement but the offset points away → center at -0.45 → clear.
    checker_right2 = make_checker("right/link0", offset=[-0.3, 0, 0])
    result2 = check_inter_arm_collision(
        checker_left, {"left/link0": np.eye(4)}, checker_right2, {"right/link0": T_right}
    )
    assert result2 is None


def test_check_pair_direct():
    checker = CollisionChecker()
    a = Sphere(radius=0.1)
    b_overlap = Sphere(radius=0.1)
    b_far = Sphere(radius=0.1)
    b_far.pose[:3, 3] = [1.0, 0, 0]

    assert checker.check_pair(a, b_overlap).is_colliding
    assert not checker.check_pair(a, b_far).is_colliding


def test_multiple_link_pairs_all_checked():
    """Every left x right geometry pair is checked, not just matching names."""
    checker_left = CollisionChecker()
    checker_left.add_link_geometry("left/link0", Sphere(radius=0.05))
    checker_left.add_link_geometry("left/link3", Sphere(radius=0.1))
    checker_right = CollisionChecker()
    checker_right.add_link_geometry("right/link5", Sphere(radius=0.05))
    T3 = np.eye(4)
    T3[:3, 3] = [0.0, 0, 0]  # left/link3 sphere at origin
    T5 = np.eye(4)
    T5[:3, 3] = [0.12, 0, 0]  # 0.12 m away: clear vs link0 (0.1 sum), hits link3 (0.15 sum)

    result = check_inter_arm_collision(
        checker_left,
        {"left/link0": np.eye(4), "left/link3": T3},
        checker_right,
        {"right/link5": T5},
    )
    assert result is not None
    assert result.pair == ("left/link3", "right/link5")
