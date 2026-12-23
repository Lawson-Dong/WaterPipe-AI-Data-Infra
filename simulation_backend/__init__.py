"""WaterPipe simulation API. Importing the API does not load a physics SDK."""

from .backend_interface import BaseSimulationBackend
from .backend_factory import create_backend
from .types import Config, SimulationState

__all__ = ["BaseSimulationBackend", "Config", "SimulationState", "create_backend"]
