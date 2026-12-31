"""Functions to handle the folders of the pipeline.

- inputData/<City>/: raw data provided by the user and intermediate files;
- src/main/resources/<City>/: the layers read by the simulation.

Input files are searched for in inputData/<City>/ first, then in src/main/resources/<City>/.
"""

from __future__ import annotations

from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]


def raw_dir(city: str) -> Path:
    """The function returns the folder inputData/<City>/, created when it does not exist."""
    folder = REPO_ROOT / "inputData" / city
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def resources_dir(city: str) -> Path:
    """The function returns the folder src/main/resources/<City>/, created when it does not exist."""
    folder = REPO_ROOT / "src" / "main" / "resources" / city
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def find_input(city: str, filename_suffix: str) -> Path | None:
    """The function returns the path of <City>_<filename_suffix>, or None when the file does not exist."""
    for folder in (raw_dir(city), resources_dir(city)):
        candidate = folder / f"{city}_{filename_suffix}"
        if candidate.exists():
            return candidate
    return None


def require_input(city: str, filename_suffix: str, label: str) -> Path:
    """The function returns the path of <City>_<filename_suffix> and raises an error when the file does not exist."""
    found = find_input(city, filename_suffix)
    if found is None:
        raise FileNotFoundError(
            f"Could not find {label} ({city}_{filename_suffix}). Searched:\n"
            f"  {raw_dir(city)}\n  {resources_dir(city)}"
        )
    return found
