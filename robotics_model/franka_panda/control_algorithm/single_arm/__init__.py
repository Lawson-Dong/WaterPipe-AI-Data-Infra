"""Panda single-arm approach and transfer profile."""

from robotics_model.common.policy import PickPolicy
from robotics_model.common.pick_place import PickPlacePolicy


class Pick(PickPolicy):
    clearance = .075
    align_fraction = .23


class Place(PickPlacePolicy):
    lift_height = .12
    align_fraction = .23


POLICIES = {"pick": Pick, "pick_place": Place}
