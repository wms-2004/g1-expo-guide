#!/usr/bin/env python3
"""Create the tested ground-layer correction for the December 2 Expo field map."""

import argparse
from hashlib import sha256
from pathlib import Path
import tempfile

import numpy as np
import yaml

from g1_nav3d.terrain import add_ground_support
from g1_nav3d.traversal import GroundReference
from g1_nav3d.voxelmap import VoxelMap


SOURCE_GRID_SHA256 = "eee107dc040bc050ba79e77d267b3df502f677cf4ce6229f690d3360248a0e5c"
REPAIR_RADIUS_M = 0.38
REFERENCE_RADIUS_M = 0.60


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path, help="original local field bundle")
    parser.add_argument("output", type=Path, help="new directory for the candidate map")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("the candidate map directory must not exist")

    map_path = args.bundle / "terrain3d.yaml"
    spec = yaml.safe_load(map_path.read_text(encoding="utf-8"))
    source_grid = map_path.with_name(spec["grid_file"])
    if sha256(source_grid.read_bytes()).hexdigest() != SOURCE_GRID_SHA256:
        parser.error("the source grid does not match the verified December 2 field map")

    mission_path = args.bundle / "waypoints-preview.yaml"
    mission = yaml.safe_load(mission_path.read_text(encoding="utf-8"))
    stations = [row for row in mission["waypoints"] if row["name"].split()[0] == "F1"]
    if len(stations) != 1:
        parser.error("expected one F1 waypoint in the field mission")

    vmap = VoxelMap.load(map_path)
    reference = GroundReference.load(map_path)
    center = reference.to_level(stations[0]["position"])[:2]
    original_ground = vmap.ground_height.copy()
    known = np.isfinite(original_ground)
    rows, cols = np.ogrid[: original_ground.shape[0], : original_ground.shape[1]]
    x = vmap.origin[0] + (rows + 0.5) * vmap.res - center[0]
    y = vmap.origin[1] + (cols + 0.5) * vmap.res - center[1]
    distance = np.hypot(x, y)
    ring = known & (distance > REPAIR_RADIUS_M) & (distance < REFERENCE_RADIUS_M)
    if not ring.any():
        parser.error("the reference ring has no known ground")
    ground_m = float(np.median(original_ground[ring]))
    repair = known & (distance <= REPAIR_RADIUS_M) & (abs(original_ground - ground_m) > 1e-5)
    if repair.sum() != 4 or not np.isclose(ground_m, 0.009432852268218994):
        parser.error("the F1 neighborhood does not match the verified four-cell repair")

    surface = np.full_like(original_ground, np.nan)
    surface[repair] = ground_m
    added = add_ground_support(vmap, surface, thickness=0.20)
    vmap.ground_height[~repair] = original_ground[~repair]
    if added != 4 or not np.array_equal(np.isfinite(vmap.ground_height), known):
        parser.error("the corrected ground support does not match the verified candidate")
    vmap.meta["f1_ground_repair"] = {
        "source_ground_grid_sha256": SOURCE_GRID_SHA256,
        "center_map_xy_m": center.tolist(),
        "cell_center_radius_m": REPAIR_RADIUS_M,
        "reference_height_map_m": ground_m,
        "reference_method": "median of known ground in the 0.38 to 0.60 m ring",
        "updated_cells_xy": np.argwhere(repair).tolist(),
        "added_ground_support_voxels": added,
    }

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as workdir:
        candidate = Path(workdir) / "candidate"
        candidate.mkdir()
        saved = Path(vmap.save(str(candidate / "refined-terrain3d")))
        map_yaml = saved.rename(candidate / "terrain3d.yaml")
        VoxelMap.load(map_yaml)
        candidate.rename(args.output)

    print(f"Updated {repair.sum()} ground cells to {ground_m:.4f} m")
    print(args.output / "terrain3d.yaml")


if __name__ == "__main__":
    main()
