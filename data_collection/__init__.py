"""Default output paths for recorded episodes and exported tables."""

from pathlib import Path

COLLECTED_DIR = Path(__file__).resolve().parents[1] / "collected_data"
DATA_DIR = COLLECTED_DIR / "data"
CSV_DIR = COLLECTED_DIR / "data_csv"
