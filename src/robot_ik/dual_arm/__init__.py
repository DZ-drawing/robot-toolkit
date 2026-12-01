"""Dual-arm coordination: master-slave transfer planning over a closed chain.

Modules:
    model       — DualArmModel: two arms in one world frame
    constraint  — ClosedChainConstraint: grip math + relative-pose error
    controller  — MasterSlaveController: object-frame transfer planning
    collision   — cross-arm collision checking

Author: Danny Zeng
License: MIT
"""

from robot_ik.dual_arm.collision import check_inter_arm_collision
from robot_ik.dual_arm.constraint import ClosedChainConstraint
from robot_ik.dual_arm.controller import DualArmTrajectoryResult, MasterSlaveController
from robot_ik.dual_arm.model import DualArmModel

__all__ = [
    "ClosedChainConstraint",
    "DualArmModel",
    "DualArmTrajectoryResult",
    "MasterSlaveController",
    "check_inter_arm_collision",
]
