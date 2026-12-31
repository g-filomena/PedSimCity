"""Prepare the input of accommodation.py for Turin, from the register of accommodation of Regione Piemonte.

The six tables of the register, published by the Comune di Torino (CC-BY, 2020), are downloaded into
inputData/<City>/accommodation/register/. The establishments within the municipality are written in
inputData/<City>/accommodation/accommodation.csv (name, type, lat, lon, beds).

About a third of the beds in the register belong to establishments without coordinates. Their beds are distributed
across the other establishments of the same type, so that the total of the city is preserved. Short-term lets
(locazioni turistiche) are not included in the register.

    python pipeline/activity/accommodation_torino.py --city Torino --comune TORINO
"""

from __future__ import annotations

import argparse
import sys
import urllib.request
from pathlib import Path

import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import paths  # noqa: E402

BASE = "https://risorse.comune.torino.it/opendata//turismo/"
TABLES = ["regpie-Albergo_3764-all.csv", "regpie-Ostello_3769-all.csv",
          "regpie-Bed_and_brea_3766-all.csv", "regpie-Affittacamer_3763-all.csv",
          "regpie-Casa_vacanze_3768-all.csv", "regpie-Alloggio_vac_3765-all.csv"]


def fetch(url: str) -> bytes:
    print(f"downloading {url}")
    request = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
    with urllib.request.urlopen(request, timeout=300) as response:
        return response.read()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--city", required=True, help="folder and file prefix, e.g. Torino")
    parser.add_argument("--comune", default="TORINO", help="the register's Comune value to keep")
    args = parser.parse_args()

    folder = paths.raw_dir(args.city) / "accommodation"
    register_dir = folder / "register"
    register_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    for table in TABLES:
        local = register_dir / table
        if not local.exists():
            local.write_bytes(fetch(BASE + table))
        frame = pd.read_csv(local, sep=";", encoding="latin-1", dtype=str, on_bad_lines="skip")
        frame = frame[frame.Comune.str.upper().str.strip() == args.comune.upper()]
        rows.append(frame[["Tipologia", "Denominazione", "Latitudine", "Longitudine",
                           "Posti_letto"]])
    register = pd.concat(rows)
    register["beds"] = pd.to_numeric(register.Posti_letto, errors="coerce")
    register["lat"] = pd.to_numeric(register.Latitudine.str.replace(",", "."), errors="coerce")
    register["lon"] = pd.to_numeric(register.Longitudine.str.replace(",", "."), errors="coerce")
    register = register[register.beds > 0]
    total = register.groupby("Tipologia").beds.sum()
    located = register[register.lat.notna() & register.lon.notna()].copy()
    scale = total / located.groupby("Tipologia").beds.sum()
    located["beds"] = located.beds * located.Tipologia.map(scale)
    out = located.rename(columns={"Denominazione": "name", "Tipologia": "type"})[
        ["name", "type", "lat", "lon", "beds"]]
    out.to_csv(folder / "accommodation.csv", index=False)
    lost = total.sum() - out.beds.sum()
    print(f"{folder / 'accommodation.csv'}: {len(out)} establishments, {out.beds.sum():.0f} beds "
          f"(register {total.sum():.0f}; {lost:.0f} in types with no located establishment)")
    for kind, factor in scale.items():
        print(f"  {kind}: located beds scaled x{factor:.2f}")


if __name__ == "__main__":
    main()
