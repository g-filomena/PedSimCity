#!/usr/bin/env python
"""The cityImage and walkscape the pipeline needs, and whether this environment has them.

- cityImage >= 3.3: networks and their cleaning, centrality, districts, barriers, buildings, sight
  lines and landmark scores.
- walkscape (its OSM modules): the pedestrian network from OSM, the street each edge belongs to and
  its class, and the street isovists.

What is imported is checked, not what pip lists: an editable install keeps the version pip read
when it was installed, whatever the checkout has become since.

  python pipeline/dependencies.py                 # both; exits 1 and says what is missing
  python pipeline/dependencies.py walkscape      # one
"""
from __future__ import annotations

import importlib
import re
import sys

CITYIMAGE_MIN = (3, 3)
WALKSCAPE_NEEDS = {
    "walkscape.from_osm": ("pedestrian_network_from_osm", "highways_from_osm", "buildings_from_osm"),
    "walkscape.from_osm.sidewalks": ("SIDEWALK_POLICIES",),
    "walkscape.streets": ("street_corridors",),
    "walkscape.isovists": ("street_isovists", "ISOVIST_COLUMNS"),
}


def _cityimage_problem() -> str | None:
    wanted = ".".join(map(str, CITYIMAGE_MIN))
    try:
        module = importlib.import_module("cityImage")
    except ImportError as e:
        return f"cityImage >= {wanted} is needed ({e})"
    version = getattr(module, "__version__", "0")
    if tuple(int(n) for n in re.findall(r"\d+", version)[:2]) < CITYIMAGE_MIN:
        return f"cityImage >= {wanted} is needed; {version} is at {module.__file__}"
    return None


def _walkscape_problem() -> str | None:
    for name, functions in WALKSCAPE_NEEDS.items():
        try:
            module = importlib.import_module(name)
        except ImportError as e:
            return f"walkscape with its OSM modules is needed ({e})"
        missing = [f for f in functions if not hasattr(module, f)]
        if missing:
            return f"{name} at {module.__file__} lacks {', '.join(missing)}"
    return None


CHECKS = {"cityImage": _cityimage_problem, "walkscape": _walkscape_problem}


def problems(names=tuple(CHECKS)) -> list[str]:
    """What is missing among ``names``, one line each; empty when everything is there."""
    return [problem for problem in (CHECKS[name]() for name in names) if problem]


def require(*names: str) -> None:
    """Stops the script when one of ``names`` (all when none is given) is missing."""
    found = problems(names or tuple(CHECKS))
    if found:
        raise SystemExit("\n".join(found) + "\nSee 'City preparation' in pipeline/README.md.")


if __name__ == "__main__":
    require(*sys.argv[1:])
