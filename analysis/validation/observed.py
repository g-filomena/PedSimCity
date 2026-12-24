"""Where the observed data are: PedSimCity-observed, a private repository beside this one.

The data on people never enter this repository. A script that reads them imports the path from here;
$PEDSIM_OBSERVED names the folder when it is elsewhere (on gdsl1, say).
"""
from __future__ import annotations

import os
from pathlib import Path

OBSERVED = Path(os.environ.get("PEDSIM_OBSERVED")
                or Path(__file__).resolve().parents[3] / "PedSimCity-observed")
TORINO_PRESENCE = OBSERVED / "torino_vodafone" / "data" / "torino_presence.gpkg"
MELBOURNE_COUNTS = OBSERVED / "melbourne_counts" / "data"
