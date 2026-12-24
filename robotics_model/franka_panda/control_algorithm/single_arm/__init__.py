"""Panda single-arm approach and transfer profile."""

from configs.robots import franka_panda as cfg
from robotics_model.common.policy import PickPolicy
from robotics_model.common.pick_place import PickPlacePolicy


class Pick(PickPolicy):
    clearance = cfg.PICK_CLEARANCE_M
    align_fraction = cfg.ALIGN_FRACTION


class Place(PickPlacePolicy):
    lift_height = cfg.LIFT_M
    align_fraction = cfg.ALIGN_FRACTION


POLICIES = {"pick": Pick, "pick_place": Place}
