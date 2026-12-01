"""Cross-arm collision checking for dual-arm setups.

Checks every left-arm geometry against every right-arm geometry using the
same three-tier dispatch as single-arm self-collision (primitives fast path,
GJK/EPA for meshes). No adjacency filtering: links of different arms are
never "adjacent".

Author: Danny Zeng
License: MIT
"""

import numpy as np

from robot_ik.collision import CollisionChecker, CollisionResult


def check_inter_arm_collision(
    checker_left: CollisionChecker,
    transforms_left: dict[str, np.ndarray],
    checker_right: CollisionChecker,
    transforms_right: dict[str, np.ndarray],
) -> CollisionResult | None:
    """Check all left-arm geometries against all right-arm geometries.

    Args:
        checker_left: collision geometry of the left arm.
        transforms_left: world link transforms from
            ``DualArmModel.link_transforms`` (keys ``"left/link{i}"``).
        checker_right: collision geometry of the right arm.
        transforms_right: world link transforms (keys ``"right/link{i}"``).

    Returns:
        CollisionResult of the first colliding pair (``pair`` holds the two
        link names), or None when no pair collides.
    """
    import copy

    for link_l, geoms_l in checker_left.link_geometries.items():
        if link_l not in transforms_left:
            continue
        for link_r, geoms_r in checker_right.link_geometries.items():
            if link_r not in transforms_right:
                continue

            T_l = transforms_left[link_l]
            T_r = transforms_right[link_r]
            for geom_l in geoms_l:
                g_l = copy.deepcopy(geom_l)
                g_l.pose = T_l @ g_l.pose
                for geom_r in geoms_r:
                    g_r = copy.deepcopy(geom_r)
                    g_r.pose = T_r @ g_r.pose

                    result = checker_left.check_pair(g_l, g_r)
                    if result.is_colliding:
                        result.pair = (link_l, link_r)
                        return result

    return None
