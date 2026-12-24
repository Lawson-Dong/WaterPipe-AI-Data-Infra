"""Public, SDK-independent task API."""

from .common import FINAL_PLACEMENT_TOLERANCE_M, STAGE_TOLERANCE_M
from .task_interface import BaseTask, TaskAssessment, TaskSpec
from .task_factory import (DEFAULT_TASK, TWO_ROBOT_ID, create_task, environments, get_task_spec,
                           list_tasks, recorded_task, register_task, resolve_task, sample_scene,
                           task_aliases)

# Snapshot of built-ins for historical imports. Live queries use the factory functions.
TASKS = list_tasks()
PLACEMENT_TASKS = tuple(key for key in TASKS if get_task_spec(key).requires_release)
ENV_IDS = {key: get_task_spec(key).env_id for key in TASKS}
ENVIRONMENTS = environments()
TASK_ALIASES = task_aliases()
PREFIXES = {key: get_task_spec(key).prefix for key in TASKS}

__all__ = [
    "TASKS", "PLACEMENT_TASKS", "ENV_IDS", "ENVIRONMENTS", "TASK_ALIASES", "PREFIXES",
    "BaseTask", "TaskAssessment", "TaskSpec", "DEFAULT_TASK", "TWO_ROBOT_ID",
    "FINAL_PLACEMENT_TOLERANCE_M", "STAGE_TOLERANCE_M", "create_task", "environments",
    "get_task_spec", "list_tasks", "recorded_task", "register_task", "resolve_task",
    "sample_scene", "task_aliases",
]
