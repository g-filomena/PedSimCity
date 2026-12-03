# Busan pilot dataset

The dashboard's Busan option uses the extracted `PedSim_data_busan_v1` bundle. Prepare it locally:

```sh
.venv312/bin/python -u pipeline/prepare_busan.py '/path/to/PedSim_data_busan_v1'
```

The script writes model-compatible network, illumination, directional-lighting and normalized-lamp files to `src/main/resources/Busan/`. GeoPackage files are stored using Git LFS in this repository. Run Maven after preparation so the files are copied to the runtime classpath.

This is an exploratory pilot, not a calibrated Busan walking model:

- The road-centreline file has no verified pedestrian access. The graph keeps its largest connected component; it may include inaccessible roads and omit isolated walkways.
- The bundle contains citywide *security-light* locations but streetlight attributes only for Suyeong-gu. Suyeong's separate security-light inventory may overlap the citywide file; coincident points are deduplicated.
- Citywide security lights lack rated power and mounting height. The adapter assumes 30 W, 100 lm/W and 5 m; Suyeong streetlights use reported power, assumed 100 lm/W and 8 m. It sums the 16 nearest lamps within 75 m using an isotropic lower-hemisphere point-source law. No luminaire photometry, building occlusion or maintenance factor is available. The resulting `mean_lux` and `min_lux` are estimates, not observations or evidence of standards compliance.
- The bundle does not include resident counts or population by administrative zone. The model therefore uses the dashboard population setting and uniform home-node fallback; its demographic and travel-demand outputs are not validated.
- Land-use polygons and bus stops are present but are not equivalent to the tagged building and destination inventory expected by the activity module. It falls back to generic destination choice.

Use a small agent fraction for smoke tests. Do not interpret route differences as a measured effect of Busan lighting until the missing streetlights, pedestrian access, population and destination data are supplied and validated.
