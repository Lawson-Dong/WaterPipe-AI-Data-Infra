"""Keep the cube in B's gripper at the final target."""

from tasks.dual_arm import TWO_ROBOT_ID, RelayTask
from tasks.task_interface import TaskFrame, TaskSpec


class Table(RelayTask):
    spec = TaskSpec("table", "Tabletop relay and hold with arm B", 2, TWO_ROBOT_ID,
                    "two_robot_pickcube", requires_release=False, handoff="table")

    def _advance(self, frame: TaskFrame) -> bool:
        if self.schema < 3:
            return self._holding(frame)
        self.advance_relay(frame)
        return self.stage >= 3 and self._holding(frame)
