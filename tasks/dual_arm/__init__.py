"""The two tabletop relays share a transfer but have different end conditions."""

from tasks.common import LIFT_HEIGHT_M, RELAY_CENTER_M
from tasks.task_interface import BaseTask, TaskFrame

TWO_ROBOT_ID = "TwoRobotPickCube-v1"


class RelayTask(BaseTask):
    def advance_relay(self, frame: TaskFrame) -> None:
        a, b = frame.held
        if self.stage == 0 and a and frame.height >= LIFT_HEIGHT_M:
            self.stage = 1
        elif self.stage == 1 and frame.resting and not (a or b) and abs(frame.xyz[1]) < RELAY_CENTER_M:
            self.stage = 2
        elif self.stage == 2 and b and (frame.height >= LIFT_HEIGHT_M or not self.spec.requires_release):
            self.stage = 3
        elif self.stage == 3 and b and frame.resting and frame.near:
            self.stage = 4
