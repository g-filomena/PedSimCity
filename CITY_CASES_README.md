# Liverpool and Busan night-model cases

This folder is a separate checkout of `g-filomena/PedSimCity` main at commit `02ea00f41446e50b7e5b77eec2f126897a86226d` (1 December 2026), with Liverpool and Busan city resources prepared from the separate Liverpool working copy. The night-model Java rules have not been changed for these cases. The web dashboard city selector includes the two cities.

## Start the dashboard

From this directory, with Java 21 and Maven installed:

```sh
MAVEN_OPTS='-Xmx8g' mvn compile exec:java@night-website
```

Open the address printed by the server, select Liverpool or Busan, and start with a small agent count. Liverpool's population is read from its census layer. Busan has no population layer and uses the population supplied on the dashboard. Selecting Liverpool sets the agent fraction to 0.00002, roughly 31 agents; selecting Busan sets it to 0.01 of the displayed population. Change these as needed.

Liverpool and Busan resource directories contain the prepared network files used by the model. Busan includes its prepared lighting files. Liverpool's lighting files are kept locally and are not distributed in this repository. To reproduce a Liverpool night run with the existing lighting estimates, separately obtain `Liverpool_edges_illuminated_continuous.gpkg` and `Liverpool_directional_lighting_lookup.csv` and place them in `src/main/resources/Liverpool/` before building. Without them, the model uses fallback lighting values; the network's `lit` field is a zero-valued placeholder and does not describe actual lighting. Liverpool also has census, buildings, POIs and barriers. The crossing files are available for later work; the night model does not use them to control crossings. The preparation scripts still refer to external source files or workstation paths, and a complete raw-data rebuild has not been demonstrated in this folder. See `pipeline/LIVERPOOL_LCR.md` and `pipeline/BUSAN.md` for original provenance and assumptions; their old dashboard instructions describe the previous checkout.

The GitHub repository uses Git LFS. The Java library needed here was downloaded, but many unrelated large files, including other city data, may remain LFS pointers. Retrieve the appropriate LFS files before running another city.

## Checks (2 December 2026)

The updated Java model compiled. One-day headless runs with 50 agents, seed 20260912, and 2 November 2026 completed for each case. Liverpool produced 10 completed walking legs (5 started in darkness) using the locally held Liverpool lighting files; Busan produced 15 (2 started in darkness). These small checks demonstrate loading and execution, not accuracy or calibration. Generated logs and results stay local under `outputs/` and are not included in the repository.

## Data limitations

- Liverpool's light levels use assumed lamp characteristics; walking access, crossings and behaviour remain to be validated. Some behavioural defaults and diagnostics use Turin reference values. The buildings supplied are a subset for activities and do not carry landmark scores; there is no street-isovist layer.
- Busan has a road-centreline network with unverified pedestrian access, incomplete lighting coverage and estimated lamp characteristics. It has no census, buildings, POIs, barriers or street-isovist layer in this setup. The model uses fallback population distribution, workplaces and destinations. Its results should not be treated as calibrated or compared directly with Liverpool as if the data coverage were equivalent.
- Both cases lack a transit-stop layer in this setup. Trips not walked stay off-street; this does not model bus-stop access and egress.
