"""Legacy names for the task registry. New callers should import tasks directly."""

from tasks import ENVIRONMENTS, PREFIXES, TASK_ALIASES, resolve_task

__all__ = ["ENVIRONMENTS", "TASK_ALIASES", "PREFIXES", "resolve_task"]
