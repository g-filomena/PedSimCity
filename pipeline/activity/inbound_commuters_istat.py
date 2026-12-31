"""Prepare the inbound commuters of an Italian city, from the ISTAT commuting matrix.

The script writes src/main/resources/<City>/<City>_inbound_commuters.csv, with the people who live outside the city and
travel to it to work or study. In the activity module, they arrive in the city by their mode of transport and continue
on foot.

Columns, the same for any national dataset:
- origin_id: ID of the municipality of residence;
- origin_x, origin_y: centroid of the municipality, in the CRS of <City>_edges.gpkg; empty when unknown;
- motive: work or study;
- mode: train, tram, metro, bus, coach, works_bus, car_driver, car_passenger, motorbike, bicycle, walk or other;
- leave_from_min, leave_to_min: time interval of the departure from home (minutes of the day);
- journey_from_min, journey_to_min: duration of the journey (minutes);
- female: 1 for women, 0 for men;
- people: number of people.

Source: ISTAT, Matrice del pendolarismo, 15th Censimento generale della popolazione (2011), downloaded into
inputData/<City>/istat_pendolarismo_2011/. In municipalities with more than 20,000 residents the values are
estimated from a sample, therefore they are not integers. The centroids are obtained from the census sections of the
region of the city.

ISTAT provides intervals for departure and duration. The following limits are assumed for the open ones: from 6:00 for the
departures before 7:15; until 10:30 for those after 9:14; 90 minutes for the journeys longer than one hour.

    python pipeline/activity/inbound_commuters_istat.py --city Torino --procom 1272
"""

from __future__ import annotations

import argparse
import collections
import csv
import io
import sys
import urllib.request
import zipfile
from pathlib import Path

import geopandas as gpd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import paths  # noqa: E402
import provenance  # noqa: E402

MATRIX_URL = ("https://www.istat.it/storage/cartografia/matrici_pendolarismo/"
              "matrici_pendolarismo_2011.zip")
GEO_URL = ("https://www.istat.it/storage/cartografia/basi_territoriali/WGS_84_UTM/2011/"
           "R{region:02d}_11_WGS84.zip")
MATRIX_MEMBER = "matrix_pendo2011_10112014.txt"
MOTIVES = {"1": "study", "2": "work"}
MODES = {"01": "train", "02": "tram", "03": "metro", "04": "bus", "05": "coach", "06": "works_bus",
         "07": "car_driver", "08": "car_passenger", "09": "motorbike", "10": "bicycle",
         "11": "other", "12": "walk"}
LEAVE = {"1": (360, 435), "2": (435, 495), "3": (495, 555), "4": (555, 630)}
JOURNEY = {"1": (5, 15), "2": (16, 30), "3": (31, 60), "4": (61, 90)}


def fetch(url: str, target) -> None:
    if target.exists():
        return
    print(f"downloading {url}")
    request = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
    with urllib.request.urlopen(request, timeout=600) as response:
        target.write_bytes(response.read())


def member(archive: zipfile.ZipFile, name: str) -> str:
    for entry in archive.namelist():
        if entry.replace("\\", "/").split("/")[-1] == name:
            return entry
    raise FileNotFoundError(f"{name} not in {archive.filename}")


def inbound_flows(matrix_zip, procom: int) -> collections.Counter:
    """The function returns the number of commuters by residence, motive, mode, departure, duration and sex."""
    province, municipality = f"{procom // 1000:03d}", f"{procom % 1000:03d}"
    flows = collections.Counter()
    with zipfile.ZipFile(matrix_zip) as archive:
        with archive.open(member(archive, MATRIX_MEMBER)) as raw:
            for line in io.TextIOWrapper(raw, encoding="latin-1"):
                p = line.split()
                # L record, another Italian municipality, usually studying or working in procom.
                if (len(p) < 14 or p[0] != "L" or p[6] != "2" or p[7] != province
                        or p[8] != municipality or (p[2] == province and p[3] == municipality)):
                    continue
                residence = int(p[2]) * 1000 + int(p[3])
                key = (residence, MOTIVES[p[5]], p[10], p[11], p[12], 1 if p[4] == "2" else 0)
                flows[key] += float(p[13])
    return flows


def centroids(geo_zip, region: int, folder, crs) -> dict:
    shapefile = folder / f"R{region:02d}_11_WGS84" / f"R{region:02d}_11_WGS84.shp"
    if not shapefile.exists():
        with zipfile.ZipFile(geo_zip) as archive:
            archive.extractall(folder)
    sections = gpd.read_file(shapefile, columns=["PRO_COM"]).to_crs(crs)
    municipalities = sections.dissolve(by="PRO_COM")
    points = municipalities.geometry.centroid
    return {int(code): (point.x, point.y) for code, point in points.items()}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--city", required=True, help="folder and file prefix, e.g. Torino")
    parser.add_argument("--procom", type=int, required=True,
                        help="ISTAT municipality code without the region, e.g. 1272 for Torino")
    parser.add_argument("--region", type=int, default=1,
                        help="ISTAT region code whose municipalities get a centroid (1, Piedmont)")
    args = parser.parse_args()

    folder = paths.raw_dir(args.city) / "istat_pendolarismo_2011"
    folder.mkdir(parents=True, exist_ok=True)
    matrix_zip = folder / "matrici_pendolarismo_2011.zip"
    fetch(MATRIX_URL, matrix_zip)
    geo_folder = paths.raw_dir(args.city) / "istat_employment_2011"
    geo_folder.mkdir(parents=True, exist_ok=True)
    geo_zip = geo_folder / f"R{args.region:02d}_11_WGS84.zip"
    fetch(GEO_URL.format(region=args.region), geo_zip)

    edges = paths.require_input(args.city, "edges.gpkg", "the street network")
    crs = gpd.read_file(edges, rows=1).crs
    flows = inbound_flows(matrix_zip, args.procom)
    where = centroids(geo_zip, args.region, geo_folder, crs)

    target = paths.resources_dir(args.city) / f"{args.city}_inbound_commuters.csv"
    with open(target, "w", newline="", encoding="utf-8") as out:
        writer = csv.writer(out)
        writer.writerow(["origin_id", "origin_x", "origin_y", "motive", "mode", "leave_from_min",
                         "leave_to_min", "journey_from_min", "journey_to_min", "female", "people"])
        for key in sorted(flows):
            residence, motive, mode, departure, duration, female = key
            x, y = where.get(residence, ("", ""))
            writer.writerow([residence, round(x, 1) if x != "" else "", round(y, 1) if y != "" else "",
                             motive, MODES.get(mode, "other"), *LEAVE[departure], *JOURNEY[duration],
                             female, round(flows[key], 2)])

    by_motive = collections.Counter()
    placed = 0.0
    for key, people in flows.items():
        by_motive[key[1]] += people
        if key[0] in where:
            placed += people
    total = sum(by_motive.values())
    print(f"{target.name}: {len(flows)} flows, {total:,.0f} people "
          f"(work {by_motive['work']:,.0f}, study {by_motive['study']:,.0f}); "
          f"{100 * placed / total:.1f}% from municipalities with a centroid")
    provenance.update(args.city, "inbound_commuters", {
        "written": provenance.now(),
        "source": "ISTAT, Matrice del pendolarismo 2011, L records into the city",
        "urls": [MATRIX_URL, GEO_URL.format(region=args.region)],
        "settings": provenance.settings(args),
        "environment": provenance.environment(),
        "inputs": [provenance.file_info(matrix_zip), provenance.file_info(geo_zip)],
        "output": provenance.file_info(target),
        "people": round(total),
    })


if __name__ == "__main__":
    main()
