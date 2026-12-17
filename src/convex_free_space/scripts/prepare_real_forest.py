#!/usr/bin/env python3
"""Copy real_planner's binary forest PCD and prepare a separate prescribed test route."""
import argparse
import hashlib
import heapq
import json
import shutil
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import binary_dilation, label
from scipy.spatial import cKDTree


def read_xyz(path):
    header = {}
    with path.open('rb') as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('Missing PCD DATA header')
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        if header['DATA'] != ['binary']:
            raise ValueError('This importer requires binary PCD')
        fields = header['FIELDS']
        sizes = list(map(int, header['SIZE']))
        counts = list(map(int, header.get('COUNT', ['1']*len(fields))))
        offsets = np.r_[0, np.cumsum(np.array(sizes)*counts)]
        indices = [fields.index(axis) for axis in ['x', 'y', 'z']]
        if any(sizes[i] != 4 or header['TYPE'][i] != 'F' or counts[i] != 1 for i in indices):
            raise ValueError('XYZ must be scalar float32')
        dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4']*3,
                          'offsets': [int(offsets[i]) for i in indices],
                          'itemsize': int(offsets[-1])})
        data = np.fromfile(stream, dtype=dtype)
    if len(data) != int(header['POINTS'][0]):
        raise ValueError('PCD point count mismatch')
    xyz = np.column_stack([data[axis] for axis in ['x', 'y', 'z']])
    if not np.isfinite(xyz).all():
        raise ValueError('Nonfinite XYZ')
    return xyz


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path('/home/diffbot/ros1_ws/real_planner/src/General-Planner/src/Planner/mars_uav_sim/perfect_drone_sim/pcd/forest.pcd'))
    args = parser.parse_args()
    ws = Path(__file__).resolve().parents[3]
    pkg = ws/'src/convex_free_space'
    xyz = read_xyz(args.source)
    destination = ws/'src/marsim/perfect_drone_sim/pcd/real_planner_forest.pcd'
    digest = hashlib.sha256(args.source.read_bytes()).hexdigest()
    if destination.exists() and hashlib.sha256(destination.read_bytes()).hexdigest() != digest:
        raise RuntimeError('Destination contains a different map; refusing to overwrite')
    if args.source.resolve() != destination.resolve():
        shutil.copy2(args.source, destination)
    destination.chmod(0o644)
    assert hashlib.sha256(destination.read_bytes()).hexdigest() == digest

    resolution, altitude, z_band, xy_clearance = .2, 2., .45, .6
    lower = np.floor(xyz[:, :2].min(axis=0)/resolution)*resolution
    upper = np.ceil(xyz[:, :2].max(axis=0)/resolution)*resolution
    shape = np.ceil((upper-lower)/resolution).astype(int)+1
    occupied = np.zeros(shape, dtype=bool)
    band = xyz[np.abs(xyz[:, 2]-altitude) <= z_band]
    indices = np.floor((band[:, :2]-lower)/resolution).astype(int)
    occupied[indices[:, 0], indices[:, 1]] = True
    radius = int(np.ceil(xy_clearance/resolution))
    xx, yy = np.mgrid[-radius:radius+1, -radius:radius+1]
    blocked = binary_dilation(occupied, structure=xx*xx+yy*yy <= radius*radius)
    # Keep the prescribed path inside the measured map rather than going around its edge.
    border = int(np.ceil(1.5/resolution))
    blocked[:border, :] = blocked[-border:, :] = True
    blocked[:, :border] = blocked[:, -border:] = True
    components, count = label(~blocked)
    if not count:
        raise RuntimeError('No free route component at test altitude')
    sizes = np.bincount(components.ravel()); sizes[0] = 0
    free = np.argwhere(components == sizes.argmax())
    def nearest(xy):
        return tuple(free[np.argmin(((lower+(free+.5)*resolution-np.asarray(xy))**2).sum(axis=1))])
    def astar(start, goal):
        queue = [(0, start)]; cost = {start: 0}; parent = {}
        while queue:
            _, point = heapq.heappop(queue)
            if point == goal:
                path = [point]
                while point != start:
                    point = parent[point]; path.append(point)
                return path[::-1]
            for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                nxt = point[0]+dx, point[1]+dy
                if not (0 <= nxt[0] < shape[0] and 0 <= nxt[1] < shape[1]) or blocked[nxt]:
                    continue
                value = cost[point]+1
                if value < cost.get(nxt, float('inf')):
                    cost[nxt] = value; parent[nxt] = point
                    heapq.heappush(queue, (value+abs(nxt[0]-goal[0])+abs(nxt[1]-goal[1]), nxt))
        raise RuntimeError('No route between anchors')
    anchors = [nearest(xy) for xy in [(-22,-5),(-10,-8),(5,-5),(20,-5),(35,-5),(42,-5),(35,-10),(20,-10),(5,-10),(-10,-10),(-22,-5)]]
    route = []
    for start, goal in zip(anchors[:-1], anchors[1:]):
        route.extend(astar(start, goal)[:-1])
    route.append(anchors[-1])
    points = np.column_stack([lower+(np.asarray(route)+.5)*resolution,
                              np.full(len(route), altitude)])
    # Check segment interiors too, relative to the input point samples.
    probes = np.concatenate([points, (points[:-1]+points[1:])/2])
    min_distance = float(cKDTree(xyz).query(probes)[0].min())
    if min_distance < .35:
        raise RuntimeError('Prescribed route too close to source point samples')
    maps = ws/'maps'; maps.mkdir(exist_ok=True)
    length = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
    metadata = {'source': str(args.source.resolve()), 'copy': str(destination.relative_to(ws)),
                'sha256': digest, 'points': len(xyz), 'minimum_xyz': xyz.min(axis=0).tolist(),
                'maximum_xyz': xyz.max(axis=0).tolist(), 'route_length_m': length,
                'route_min_distance_to_point_samples_m': min_distance,
                'route_altitude_m': altitude, 'route_vertical_band_m': z_band,
                'route_xy_dilation_m': xy_clearance, 'route_grid_resolution_m': resolution,
                'note': 'PCD used only to prescribe test motion; online known-free comes solely from ROG scans.'}
    (maps/'real_forest_source.json').write_text(json.dumps(metadata, indent=2)+'\n')
    (maps/'real_forest_path.json').write_text(json.dumps({'points': points.tolist(), 'length_m': length, 'source_sha256': digest})+'\n')
    config = yaml.safe_load((pkg/'config/marsim_large.yaml').read_text())
    config['pcd_name'] = destination.name
    config['init_position'] = dict(zip(['x', 'y', 'z'], map(float, points[0])))
    (pkg/'config/marsim_real_forest.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out = ws/'results/real_forest'; out.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(14, 5))
    view = xyz[(xyz[:, 2] > .8)&(xyz[:, 2] < 3.2)]
    ax.scatter(view[:, 0], view[:, 1], c=view[:, 2], cmap='Greys', s=.6, alpha=.65)
    ax.plot(points[:, 0], points[:, 1], color='#e56a16', lw=1.5, label='Prescribed test route, z=2 m')
    ax.scatter(*points[0, :2], c='#1673b8', s=50, label='Start', zorder=5)
    ax.set(xlabel='X / m', ylabel='Y / m', title='real_planner forest.pcd: flight-height obstacles and test route', aspect='equal')
    ax.legend(); fig.tight_layout(); fig.savefig(out/'route.png', dpi=160); plt.close(fig)
    print(json.dumps(metadata, indent=2))


if __name__ == '__main__':
    main()
