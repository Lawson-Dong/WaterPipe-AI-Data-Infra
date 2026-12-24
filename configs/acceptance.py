"""Per-combination quality gates. No simulation or file access on import."""

from decimal import Decimal, ROUND_CEILING
from math import isfinite
from numbers import Real

from .dataset import V3_MAX_PLACEMENT_TOLERANCE_M

MIN_SUCCESS_RATE = 0.99
FINAL_PLACEMENT_TOLERANCE_M = V3_MAX_PLACEMENT_TOLERANCE_M  # Released placements only
ACCEPTANCE_SEED_START = 10000
ACCEPTANCE_SEED_COUNT = 100
ACCEPTANCE_STEPS = 500
DEFAULT_WORKERS = 3


def required_successes(count: int, rate: float = MIN_SUCCESS_RATE) -> int:
    """Round up the exact decimal proportion, including for non-100 sample sets."""
    if type(count) is not int or count < 1 or not 0 < rate <= 1:
        raise ValueError("Expected a positive sample count and a success rate in (0, 1]")
    return int((Decimal(str(rate)) * count).to_integral_value(rounding=ROUND_CEILING))


def validate_tolerance(value: float) -> None:
    if (not isinstance(value, Real) or not isfinite(value)
            or not 0 < value <= V3_MAX_PLACEMENT_TOLERANCE_M):
        raise ValueError(f"Invalid placement_tolerance, maximum {V3_MAX_PLACEMENT_TOLERANCE_M:g} m")


validate_tolerance(FINAL_PLACEMENT_TOLERANCE_M)
required_successes(ACCEPTANCE_SEED_COUNT)  # Validate the configured sample count and rate
ACCEPTANCE_SEEDS = range(ACCEPTANCE_SEED_START, ACCEPTANCE_SEED_START + ACCEPTANCE_SEED_COUNT)
if ACCEPTANCE_SEEDS.start < 0 or ACCEPTANCE_SEEDS.stop > 2**32:
    raise ValueError("Acceptance seeds must fit in uint32")
if any(type(n) is not int or n < 1 for n in (ACCEPTANCE_STEPS, DEFAULT_WORKERS)):
    raise ValueError("Acceptance steps and workers must be positive integers")
