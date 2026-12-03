"""Join a published open Nomis workplace employees table to 2011 MSOA boundaries.

Input table: NTEM Open Data Bundle, raw/bres_counts/bres_total/
bres_msoa_counts_total_2015_2023.csv, Nomis extract dated 26 May 2025.
Boundary: ONS MSOA December 2011 generalised clipped boundaries, six LCR districts.
"""
import csv
from pathlib import Path

import geopandas as gpd
import pandas as pd
import shapely

ROOT = Path(__file__).resolve().parent.parent
SOURCE = ROOT / 'inputData/Liverpool'


def main():
    with (SOURCE / 'bres_msoa_employees_2015_2023_nomis.csv').open(newline='', encoding='utf-8-sig') as f:
        rows = list(csv.reader(f))
    header = next(i for i, r in enumerate(rows) if r and r[0] == 'Area')
    year_col = rows[header].index('2023')
    if ['Employment status:', 'Employees'] not in rows[:header]:
        raise ValueError('First table is not the total employees table')
    data = []
    for row in rows[header + 1:]:
        if row and row[0] == 'Business Register and Employment Survey : open access':
            break
        if row and row[0].startswith('msoa2011:') and len(row) > year_col:
            code, name = row[0].removeprefix('msoa2011:').split(' : ', 1)
            value = pd.to_numeric(row[year_col], errors='coerce')
            data.append((code, name, value))
    counts = pd.DataFrame(data, columns=['msoa11cd', 'name', 'employees'])
    if counts.msoa11cd.duplicated().any():
        raise ValueError('Duplicate MSOA codes in employment table')
    boundary = gpd.read_file(SOURCE / 'lcr_msoa2011_ons.geojson').to_crs(27700)
    result = boundary.merge(counts, left_on='MSOA11CD', right_on='msoa11cd', how='left', validate='one_to_one')
    missing = result[result.employees.isna()]
    if len(missing):
        raise ValueError(f'Missing employee values: {missing.MSOA11CD.tolist()}')
    if len(result) != 200 or (result.employees < 0).any():
        raise ValueError('Unexpected boundary count or negative employee count')
    result = result[['MSOA11CD', 'MSOA11NM', 'employees', 'geometry']]
    result['employees'] = result.employees.astype(float)
    invalid = ~result.geometry.is_valid
    if invalid.any():
        result.loc[invalid, 'geometry'] = shapely.make_valid(result.loc[invalid, 'geometry'].to_numpy())
        print(f'Repaired {invalid.sum()} invalid source geometries')
    if not result.geometry.is_valid.all():
        raise ValueError('Some boundaries could not be repaired')
    dest = ROOT / 'src/main/resources/Liverpool/Liverpool_employment.gpkg'
    result.to_file(dest, driver='GPKG', layer='Liverpool_employment')
    print(f'Wrote {len(result)} employment zones, {result.employees.sum():.0f} rounded workplace employees: {dest}')
    print(result.assign(area=result.MSOA11NM.str.rsplit(' ', n=1).str[0]).groupby('area').employees.agg(['count', 'sum']).to_string())


if __name__ == '__main__':
    main()
