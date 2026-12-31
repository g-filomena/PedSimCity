"""Execute the steps that prepare the street lighting of a city (02, 03 and 04).

Step 02 is chosen on the basis of the lamp inventory available: 02_street_lights_torino.py for
<City>_puntiLuce.gpkg, 02_street_lights_generic.py for <City>_streetlights.gpkg. The steps whose output already
exists are skipped, unless --force is passed.

    python pipeline/night/build_lighting.py --city Torino
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import paths  # noqa: E402
import provenance  # noqa: E402


PIPELINE_DIR = Path(__file__).resolve().parent

# constants recorded in the provenance file of the city
RECORDED_CONSTANTS = {
    "lighting.py": ("FALLOFF_LAW", "MIN_LUX", "NEGLIGIBLE_LUX"),
    "02_street_lights_torino.py": ("NO_POLE_HEIGHT_M", "DEFAULT_POWER_W", "DEFAULT_HEIGHT_M",
                                   "DEFAULT_EFFICACY_LM_W"),
    "02_street_lights_generic.py": ("ASSUMED_POWER_W", "ASSUMED_HEIGHT_M", "ASSUMED_EFFICACY_LM_W",
                                    "ASSUMED_DLOR"),
    "03_street_lights.py": ("SAMPLE_SPACING_M", "ARCADE_DEPTH_M"),
    "04_directional_lighting.py": ("VISIBILITY_HORIZON_M",),
}


def recorded_constants() -> dict:
    """The function reads the values of RECORDED_CONSTANTS from the scripts."""
    values = {}
    for script, names in RECORDED_CONSTANTS.items():
        source = (PIPELINE_DIR / script).read_text(encoding="utf-8")
        for name in names:
            match = re.search(rf"^{name} = (.+?)\s*(?:#.*)?$", source, re.MULTILINE)
            if match:
                values[f"{script}:{name}"] = match.group(1)
    return values


def write_provenance(city: str, steps: dict) -> None:
    """The function writes the section "lighting" of the provenance file of the city."""
    inputs = [paths.find_input(city, suffix) for suffix in
              ("puntiLuce.gpkg", "streetlights.gpkg", "streetlights_with_radius.gpkg",
               "edges.gpkg", "buildings.gpkg", "obstructions.gpkg")]
    outputs = [paths.find_input(city, suffix) for suffix in
               ("edges_illuminated_continuous.gpkg", "directional_lighting_lookup.csv",
                "nodes_2m_densified_illuminated.gpkg")]
    path = provenance.update(city, "lighting", {
        "written": provenance.now(),
        "command": sys.argv,
        "steps": steps,
        "constants": recorded_constants(),
        "environment": provenance.environment(),
        "inputs": [provenance.file_info(p) for p in inputs if p is not None],
        "outputs": [provenance.file_info(p) for p in outputs if p is not None],
    })
    print(f"provenance written to {path}")

# steps 03 and 04: script and output, used to verify whether the step has been executed
SHARED_STEPS = [
    ("03_street_lights.py", "edges_illuminated_continuous.gpkg"),
    ("04_directional_lighting.py", "directional_lighting_lookup.csv"),
]


def pick_adapter(city: str) -> str:
    """The function returns the script for step 02, on the basis of the lamp inventory of the city."""
    if paths.find_input(city, "puntiLuce.gpkg") is not None:
        return "02_street_lights_torino.py"
    if paths.find_input(city, "streetlights.gpkg") is not None:
        return "02_street_lights_generic.py"
    raise FileNotFoundError(
        f"No lamp inventory ({city}_puntiLuce.gpkg or {city}_streetlights.gpkg) in "
        f"inputData/{city} or the resources folder."
    )


def run_step(script: str, city: str) -> None:
    print(f"[RUN] {script}")
    subprocess.run(
        [sys.executable, str(PIPELINE_DIR / script), "--city", city],
        check=True,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Build street-lighting data from a lamp inventory.")
    parser.add_argument("--city", required=True,
                        help="City name: folder under inputData/ and src/main/resources/, "
                             "and the <City>_* file prefix.")
    parser.add_argument("--force", action="store_true", help="Re-run steps even if their output exists.")
    args = parser.parse_args()

    city = args.city
    print(f"city: {city}")

    # step 02
    existing = paths.find_input(city, "streetlights_with_radius.gpkg")
    steps = {}
    if existing is not None and not args.force:
        print(f"[SKIP] step 2 ({existing.name} exists)")
        steps["02"] = "skipped: output present"
    else:
        adapter = pick_adapter(city)
        run_step(adapter, city)
        steps["02"] = f"ran {adapter} {provenance.now()}"

    for script, output_suffix in SHARED_STEPS:
        existing = paths.find_input(city, output_suffix)
        if existing is not None and not args.force:
            print(f"[SKIP] {script} ({existing.name} exists)")
            steps[script[:2]] = "skipped: output present"
            continue
        run_step(script, city)
        steps[script[:2]] = f"ran {script} {provenance.now()}"

    write_provenance(city, steps)
    print(f"Done. Lighting data ready in {paths.resources_dir(city)}")


if __name__ == "__main__":
    main()
