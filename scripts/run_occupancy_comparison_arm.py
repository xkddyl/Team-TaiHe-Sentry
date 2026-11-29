#!/usr/bin/env python3
"""Run one frozen occupancy implementation on a shared deterministic input."""

from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from sentry_slam.slam_node import SlamNode


PARAMETERS = {
    "occupancy_resolution_m": 0.1,
    "occupancy_min_x_m": -8.0,
    "occupancy_max_x_m": 8.0,
    "occupancy_min_y_m": -6.0,
    "occupancy_max_y_m": 6.0,
    "occupancy_min_height_m": 0.12,
    "occupancy_max_height_m": 1.5,
    "occupancy_ray_stride": 1,
    "occupancy_free_log_odds": -0.35,
    "occupancy_occupied_log_odds": 0.75,
    "occupancy_clamp_min": -4.0,
    "occupancy_clamp_max": 4.0,
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    payload = np.load(args.input, allow_pickle=False)
    points = payload["points"]
    origin = payload["origin"]
    node = SlamNode.__new__(SlamNode)
    node.get_parameter = lambda name: SimpleNamespace(value=PARAMETERS[name])
    node.occupancy_log_odds = None
    node.occupancy_observed = None
    started = time.perf_counter()
    node.integrate_occupancy(points, origin)
    elapsed = time.perf_counter() - started
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        args.output,
        log_odds=node.occupancy_log_odds,
        observed=node.occupancy_observed,
    )
    digest = hashlib.sha256(
        node.occupancy_log_odds.tobytes() + node.occupancy_observed.tobytes()
    ).hexdigest()
    print(
        json.dumps(
            {
                "elapsed_wall_s": elapsed,
                "observed_cells": int(node.occupancy_observed.sum()),
                "occupied_cells": int(
                    (
                        node.occupancy_observed
                        & (
                            node.occupancy_log_odds
                            >= PARAMETERS["occupancy_occupied_log_odds"]
                        )
                    ).sum()
                ),
                "free_cells": int(
                    (
                        node.occupancy_observed
                        & (
                            node.occupancy_log_odds
                            <= -PARAMETERS["occupancy_free_log_odds"]
                        )
                    ).sum()
                ),
                "output_sha256": digest,
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
