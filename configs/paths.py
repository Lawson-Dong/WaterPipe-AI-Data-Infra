"""Absolute defaults derived from the checkout. Path construction does not create directories."""

from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
COLLECTED_DIR = PROJECT_ROOT / "collected_data"
HDF5_FOLDER = "data"
CSV_FOLDER = "data_csv"
DATA_DIR = COLLECTED_DIR / HDF5_FOLDER
CSV_DIR = COLLECTED_DIR / CSV_FOLDER
CACHE = PROJECT_ROOT / ".cache"
ACCEPTANCE_DIR = CACHE / "acceptance"
MODEL_CACHE = CACHE / "models"
MS_ASSET_DIR = CACHE / "assets"
MPL_CACHE = CACHE / "matplotlib"
