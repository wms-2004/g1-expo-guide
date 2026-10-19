"""Offline floor-supported occupancy projection; preserves PCD XY coordinates."""
import argparse
import json
from pathlib import Path
import numpy as np
import yaml


def project(points, resolution=0.05, floor_z=-1.25, floor_tolerance=0.12,
            obstacle_min_height=0.20, obstacle_max_height=1.8,
            min_obstacle_points=1, padding=0.5, max_cells=25000000):
    if not all(np.isfinite(x) for x in (resolution, floor_z, floor_tolerance,
            obstacle_min_height, obstacle_max_height, padding)):
        raise ValueError('Parameters must be finite')
    if (resolution <= 0 or floor_tolerance <= 0 or padding < 0 or
            obstacle_min_height <= floor_tolerance or
            obstacle_max_height <= obstacle_min_height or min_obstacle_points < 1 or max_cells < 1):
        raise ValueError('Invalid resolution, floor/obstacle bands or cell limit')
    points = np.asarray(points)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('Expected Nx3 points')
    lower, upper = np.full(2, np.inf), np.full(2, -np.inf)
    floor_count = 0

    def batches():
        for start in range(0, len(points), 500000):
            xyz = points[start:start+500000]
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            h = xyz[:, 2]-floor_z
            ground = np.abs(h) <= floor_tolerance
            obstacle = (h >= obstacle_min_height) & (h <= obstacle_max_height)
            yield xyz, ground, obstacle

    for xyz, ground, obstacle in batches():
        relevant = xyz[ground | obstacle, :2]
        floor_count += int(ground.sum())
        if len(relevant):
            lower = np.minimum(lower, relevant.min(axis=0))
            upper = np.maximum(upper, relevant.max(axis=0))
    if floor_count == 0:
        raise ValueError('No ground points: check --floor-z and --floor-tolerance')
    origin = np.floor((lower-padding)/resolution)*resolution
    shape = np.floor((upper+padding-origin)/resolution).astype(int)+1
    width, height = map(int, shape)
    if width*height > max_cells:
        raise ValueError(f'Grid {width}x{height} exceeds {max_cells} cells; inspect outliers or increase resolution')
    floor = np.zeros((height, width), dtype=bool)
    obstacles = np.zeros((height, width), dtype=np.uint32)
    for xyz, ground, obstacle in batches():
        relevant = ground | obstacle
        xy = np.floor((xyz[relevant, :2]-origin)/resolution).astype(int)
        g, o = ground[relevant], obstacle[relevant]
        floor[xy[g, 1], xy[g, 0]] = True
        np.add.at(obstacles, (xy[o, 1], xy[o, 0]), 1)
    grid = np.full((height, width), 205, dtype=np.uint8)
    grid[floor] = 254
    grid[obstacles >= min_obstacle_points] = 0  # Obstacles override floor support.
    stats = dict(width=width, height=height, floor_points=floor_count,
        free_cells=int((grid == 254).sum()), occupied_cells=int((grid == 0).sum()),
        unknown_cells=int((grid == 205).sum()))
    if stats['free_cells'] == 0:
        raise ValueError('No free cells after projection; check height bands')
    return grid, [float(origin[0]), float(origin[1]), 0.0], stats


def write_map(prefix, grid, origin, resolution, metadata, overwrite=False):
    prefix = Path(prefix).expanduser().resolve()
    files = [Path(str(prefix)+suffix) for suffix in ('.pgm', '.yaml', '.json')]
    if not overwrite and any(p.exists() for p in files):
        raise FileExistsError('Map output exists; choose another prefix or pass --overwrite')
    prefix.parent.mkdir(parents=True, exist_ok=True)
    height, width = grid.shape
    # PGM row 0 is top; OccupancyGrid row 0 is bottom. XY itself is never mirrored.
    files[0].write_bytes(f'P5\n{width} {height}\n255\n'.encode('ascii') + grid[::-1].tobytes())
    files[1].write_text(yaml.safe_dump(dict(image=files[0].name, mode='trinary',
        resolution=float(resolution), origin=origin, negate=0,
        occupied_thresh=0.65, free_thresh=0.196), sort_keys=False))
    files[2].write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+'\n')
    return files[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('--output', required=True, help='Output prefix without extension')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--floor-z', type=float, default=-1.25,
        help='Floor elevation in unchanged PCD coordinates, metres')
    parser.add_argument('--floor-tolerance', type=float, default=0.12)
    parser.add_argument('--obstacle-min-height', type=float, default=0.20,
        help='Height ABOVE floor, metres')
    parser.add_argument('--obstacle-max-height', type=float, default=1.8)
    parser.add_argument('--min-obstacle-points', type=int, default=1)
    parser.add_argument('--padding', type=float, default=0.5)
    parser.add_argument('--max-cells', type=int, default=25000000)
    parser.add_argument('--overwrite', action='store_true')
    args = parser.parse_args()
    if not args.pcd.is_file():
        parser.error('PCD does not exist: '+str(args.pcd))
    try:
        import open3d as o3d  # Existing PC2 localization venv; binary/compressed/ascii PCD.
        cloud = o3d.io.read_point_cloud(str(args.pcd))
        options = {key: getattr(args, key) for key in ('resolution', 'floor_z',
            'floor_tolerance', 'obstacle_min_height', 'obstacle_max_height',
            'min_obstacle_points', 'padding', 'max_cells')}
        grid, origin, stats = project(np.asarray(cloud.points), **options)
        metadata = dict(source_pcd=str(args.pcd.resolve()), parameters=options,
            origin=origin, stats=stats, convention='same XY as input PCD; unknown unless floor-supported')
        result = write_map(args.output, grid, origin, args.resolution, metadata, args.overwrite)
        print('Map YAML:', result)
        print(json.dumps(stats, ensure_ascii=False))
    except (ImportError, ValueError, OSError) as exc:
        parser.exit(1, str(exc)+'\n')


if __name__ == '__main__':
    main()
