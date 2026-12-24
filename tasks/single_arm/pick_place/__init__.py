"""A supported release is valid only after a lift."""

from configs.task import MIN_TRANSFER_M
from tasks.common import LIFT_HEIGHT_M
from tasks.task_interface import BaseTask, TaskFrame, TaskSpec


class PickPlace(BaseTask):
    spec = TaskSpec("pick_place", "Lift, place, release and retreat", 1, "PandaPickPlace-v1",
                    "pickplace", requires_release=True, aliases=("pick-place",), min_transfer_m=MIN_TRANSFER_M)

    def _advance(self, frame: TaskFrame) -> bool:
        if frame.held[0] and frame.height >= LIFT_HEIGHT_M:
            self.stage = 4
        return self._placed(frame)
