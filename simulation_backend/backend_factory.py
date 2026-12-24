"""Lazy backend discovery by explicit name."""

from importlib import import_module

from configs.runtime import DEFAULT_BACKEND
from .backend_interface import BaseSimulationBackend
from .types import Config

BACKENDS = {
    "maniskill": ("simulation_framework.maniskill.adapter", "ManiSkillBackend"),
    "mujoco": ("physics_engine.mujoco.adapter", "MuJoCoBackend"),
}


def create_backend(name: str = DEFAULT_BACKEND, config: Config | None = None) -> BaseSimulationBackend:
    if name not in BACKENDS:
        raise ValueError(f"Unknown backend {name!r}. Choose from {tuple(BACKENDS)}")
    module, adapter = BACKENDS[name]
    cls = getattr(import_module(f".{module}", __package__), adapter)
    return cls(config or Config())
