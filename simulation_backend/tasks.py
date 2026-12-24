"""Legacy progress API. Task state and rules live in the tasks package."""

from configs.dataset import SCHEMA_VERSION
from tasks import create_task


class TaskProgress:
    """Preserve the original robot spec and writable counters for older callers."""

    def __init__(self, task, spec, schema: int = SCHEMA_VERSION):
        self.task, self.spec, self.schema = task, spec, schema
        self._progress = create_task(task, spec, schema)

    @property
    def stage(self) -> int:
        return self._progress.stage

    @stage.setter
    def stage(self, value: int) -> None:
        self._progress.stage = value

    @property
    def shared_frames(self) -> int:
        return self._progress.shared_frames

    @shared_frames.setter
    def shared_frames(self, value: int) -> None:
        self._progress.shared_frames = value

    def evaluate(self, arms, cube) -> bool:
        return self._progress.evaluate(arms, cube)
