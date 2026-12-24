"""Single registry of task classes. Instances are never cached."""

from __future__ import annotations

from typing import TYPE_CHECKING

from configs.dataset import SCHEMA_VERSION
from configs.runtime import DEFAULT_HANDOFF, DEFAULT_TASK

from .dual_arm import TWO_ROBOT_ID
from .dual_arm.air_handoff import AirHandoff
from .dual_arm.table import Table
from .dual_arm.tabletop_relay import TabletopRelay
from .single_arm.pick import Pick
from .single_arm.pick_place import PickPlace
from .task_interface import BaseTask, TaskSpec

if TYPE_CHECKING:
    from robotics_model.common.spec import RobotSpec

_REGISTRY: dict[str, type[BaseTask]] = {}


def list_tasks() -> tuple[str, ...]:
    return tuple(_REGISTRY)


def task_aliases() -> dict[str, str]:
    names = {key: key for key in _REGISTRY}
    for key, cls in _REGISTRY.items():
        names.update(dict.fromkeys(cls.spec.aliases, key))
    return names


def environments() -> tuple[str, ...]:
    return tuple(dict.fromkeys(cls.spec.env_id for cls in _REGISTRY.values() if cls.spec.via_env))


def register_task(cls: type[BaseTask]) -> None:
    spec = cls.spec
    names = (spec.task_id, *spec.aliases)
    if not all(names) or len(set(names)) != len(names) or set(names).intersection(task_aliases()):
        raise ValueError(f"Invalid or duplicate task ID or alias: {names}")
    if spec.num_arms not in (1, 2):
        raise ValueError(f"{spec.task_id} requires an unsupported arm count")
    for registered in _REGISTRY.values():
        other = registered.spec
        if (spec.via_env and other.via_env and spec.env_id == other.env_id
                and spec.handoff == other.handoff):
            raise ValueError(f"Duplicate environment selector: {spec.env_id} / {spec.handoff}")
    _REGISTRY[spec.task_id] = cls


for _task in (Pick, PickPlace, TabletopRelay, AirHandoff, Table):
    register_task(_task)


def _task_class(name: str) -> type[BaseTask]:
    if name in _REGISTRY:
        return _REGISTRY[name]
    canonical = task_aliases().get(name)
    if canonical is None:
        raise ValueError(f"Unknown task {name!r}. Choose from {list_tasks()}")
    return _REGISTRY[canonical]


def get_task_spec(name: str) -> TaskSpec:
    return _task_class(name).spec


def create_task(task: str, robot: RobotSpec, schema: int = SCHEMA_VERSION, *,
                placement_tolerance_m: float | None = None) -> BaseTask:
    instance = _task_class(task)(robot, schema)
    if placement_tolerance_m is not None and schema >= 3 and instance.spec.requires_release:
        from configs.acceptance import validate_tolerance
        validate_tolerance(placement_tolerance_m)
        instance.tolerance_m = placement_tolerance_m
    return instance


def sample_scene(task: str, seed: int):
    return _task_class(task).sample(seed)


def resolve_task(env_id: str | None = None, task: str = DEFAULT_TASK,
                 handoff: str | None = None) -> str:
    """Resolve CLI arguments, including the original Gym IDs and handoff alias."""
    if handoff is not None and env_id != TWO_ROBOT_ID:
        raise ValueError(f"--handoff requires --env {TWO_ROBOT_ID}")
    if env_id is None:
        return get_task_spec(task).task_id
    mode = handoff if handoff is not None else (DEFAULT_HANDOFF if env_id == TWO_ROBOT_ID else "none")
    for cls in _REGISTRY.values():
        spec = cls.spec
        if spec.via_env and spec.env_id == env_id and spec.handoff == mode:
            return spec.task_id
    raise ValueError(f"Unknown environment or handoff: {env_id!r}, {handoff!r}")


def recorded_task(attrs) -> str:
    """v1 used a table relay when the handoff field was absent."""
    env_id = attrs["env_id"]
    if int(attrs.get("schema_version", 1)) == 1:
        mode = attrs.get("handoff", "table") if env_id == TWO_ROBOT_ID else None
        return resolve_task(env_id=env_id, handoff=mode)
    spec = get_task_spec(attrs["task_name"])
    if env_id != spec.env_id:
        raise ValueError(f"Environment {env_id!r} does not match task {spec.task_id}")
    return spec.task_id
