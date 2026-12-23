"""Lazy backend discovery by explicit name."""

from importlib import import_module

from .backend_interface import BaseSimulationBackend
from .types import Config

BACKENDS = {
    "maniskill": ("maniskill.adapter", "ManiSkillBackend"),
    "mujoco": ("mujoco.adapter", "MuJoCoBackend"),
}


def create_backend(name: str = "maniskill", config: Config | None = None) -> BaseSimulationBackend:
    if name not in BACKENDS:
        raise ValueError(f"Unknown backend {name!r}. Choose from {tuple(BACKENDS)}")
    module, adapter = BACKENDS[name]
    cls = getattr(import_module(f".{module}", __package__), adapter)
    return cls(config or Config())
