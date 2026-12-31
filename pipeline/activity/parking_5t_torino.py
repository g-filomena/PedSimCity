"""Download the input of parking.py for Turin, into inputData/<City>/parking/:

- parking.csv: name, lat, lon and capacity of the car parks, from 5T (https://opendata.5t.torino.it/get_pk, CC-BY);
- ztl_geo.zip: limited traffic zones, from the geoportal of the Comune di Torino.

    python pipeline/activity/parking_5t_torino.py --city Torino
"""

from __future__ import annotations

import argparse
import sys
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import paths  # noqa: E402

PARKING_URL = "https://opendata.5t.torino.it/get_pk"
ZTL_URL = "http://geoportale.comune.torino.it/geodati/zip/ztl_geo.zip"


def fetch(url: str) -> bytes:
    print(f"downloading {url}")
    request = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
    with urllib.request.urlopen(request, timeout=300) as response:
        return response.read()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--city", required=True, help="folder and file prefix, e.g. Torino")
    args = parser.parse_args()

    folder = paths.raw_dir(args.city) / "parking"
    folder.mkdir(parents=True, exist_ok=True)
    root = ET.fromstring(fetch(PARKING_URL))
    rows = [{"name": e.attrib["Name"], "lat": float(e.attrib["lat"]),
             "lon": float(e.attrib["lng"]), "capacity": int(e.attrib["Total"])}
            for e in root.iter() if e.tag.endswith("PK_data")]
    pd.DataFrame(rows).to_csv(folder / "parking.csv", index=False)
    (folder / "ztl_geo.zip").write_bytes(fetch(ZTL_URL))
    print(f"{folder}: parking.csv ({len(rows)} structures), ztl_geo.zip")


if __name__ == "__main__":
    main()
