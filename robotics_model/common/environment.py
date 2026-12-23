"""Resolve CLI task names and select engine-independent scripted controllers."""

from simulation_backend.types import ENV_IDS, TASKS

ENVIRONMENTS = tuple(dict.fromkeys(ENV_IDS.values()))
TASK_ALIASES = {**{name: name for name in TASKS}, "pick-place": "pick_place"}
PREFIXES = {"pick": "pickcube", "pick_place": "pickplace", "dual_arm": "dual_place",
            "air_handoff": "two_robot_pickcube", "table": "two_robot_pickcube"}


def resolve_task(env_id: str | None, task: str, handoff: str | None) -> str:
    if env_id is None:
        return TASK_ALIASES[task]
    if env_id == ENV_IDS["air_handoff"]:
        return "table" if handoff == "table" else "air_handoff"
    return next(name for name, value in ENV_IDS.items() if value == env_id)
