"""Reach the goal while holding the cube."""

from tasks.task_interface import BaseTask, TaskFrame, TaskSpec


class Pick(BaseTask):
    spec = TaskSpec("pick", "Grasp and hold the cube at the target", 1, "PickCube-v1",
                    "pickcube", requires_release=False)

    def _advance(self, frame: TaskFrame) -> bool:
        return self._holding(frame)
