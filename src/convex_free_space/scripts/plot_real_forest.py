#!/usr/bin/env python3
"""Plot exact horizontal sections of saved convex halfspaces with matching snapshot voxels."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, Patch
from matplotlib.colors import ListedColormap
from prepare_real_forest import read_xyz


def section(planes, origin, upper, z):
    polygon = np.array([[origin[0], origin[1]], [upper[0], origin[1]],
                        [upper[0], upper[1]], [origin[0], upper[1]]])
    for plane in planes:
        if len(polygon) < 3:
            return np.empty((0, 2))
        distances = polygon @ plane[:2]+plane[2]*z+plane[3]
        output = []
        for i, start in enumerate(polygon):
            end = polygon[(i+1) % len(polygon)]
            ds, de = distances[i], distances[(i+1) % len(polygon)]
            inside_s, inside_e = ds <= 1e-9, de <= 1e-9
            if inside_s != inside_e:
                output.append(start+(end-start)*ds/(ds-de))
            if inside_e:
                output.append(end)
        polygon = np.asarray(output)
    return polygon


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    ws = Path(__file__).resolve().parents[3]
    xyz = read_xyz(ws/'src/marsim/perfect_drone_sim/pcd/real_planner_forest.pcd')
    maps = {r['seq']: r for r in map(json.loads, (args.run/'mapping.jsonl').read_text().splitlines())}
    odometry = np.loadtxt(args.run/'odometry.csv', delimiter=',')
    selected = [('015', 'A: dense forest'), ('045', 'B: more open passage')]
    fig = plt.figure(figsize=(14, 10))
    gs = fig.add_gridspec(2, 2, height_ratios=[.65, 1])
    overview = fig.add_subplot(gs[0, :])
    band = xyz[(xyz[:, 2] > .8)&(xyz[:, 2] < 3.2)]
    overview.scatter(band[:, 0], band[:, 1], s=.5, color='#567264', alpha=.5, rasterized=True)
    overview.plot(odometry[:, 1], odometry[:, 2], color='#d76817', lw=2, label='Executed test path (60 m)')
    overview.set(xlabel='World X / m', ylabel='World Y / m', aspect='equal',
                 title='real_planner forest.pcd | 281,253 source points | flight-height context')
    overview.legend(loc='lower right')
    for column, (name, label) in enumerate(selected):
        data = json.loads((args.run/f'online_{name}_map.json').read_text())
        metric = data['metrics']
        grid = np.load(args.run/f'online_{name}.npz')
        origin, resolution, occupied = grid['origin'], float(grid['resolution']), grid['occupied']
        assert int(grid['seq']) == metric['source_seq']
        upper = origin+np.array(occupied.shape)*resolution
        k = int(np.argmin(np.abs(origin[2]+(np.arange(occupied.shape[2])+.5)*resolution-2)))
        z = origin[2]+(k+.5)*resolution
        ax = fig.add_subplot(gs[1, column])
        ax.imshow(occupied[:, :, k].T, origin='lower', interpolation='nearest',
                  extent=(origin[0], upper[0], origin[1], upper[1]),
                  cmap=ListedColormap(['#ffffff', '#a2a8ad']), vmin=0, vmax=1)
        for region in data['regions']:
            polygon = section(np.asarray(region['planes']), origin, upper, z)
            if len(polygon) >= 3:
                ax.add_patch(Polygon(polygon, facecolor='#199abd', edgecolor='#08748c',
                                     alpha=.22, lw=.65))
        position = np.asarray(maps[metric['source_seq']]['position'])
        ax.plot(position[0], position[1], '*', color='#e36b12', ms=13, markeredgecolor='white')
        ax.set(xlim=(origin[0], upper[0]), ylim=(origin[1], upper[1]), aspect='equal',
               xlabel='World X / m', ylabel='World Y / m',
               title=f"{label} | seq {metric['source_seq']} | z={z:.1f} m\n"
                     f"3D certified coverage {metric['coverage_lower_bound']:.1%} | "
                     f"{metric['regions']} regions | {metric['extraction_seconds']*1000:.1f} ms\n"
                     f"{metric['status']}")
        overview.add_patch(Rectangle(origin[:2], *(upper-origin)[:2], fill=False,
                                    edgecolor='#08748c', lw=1.8))
        overview.text(position[0], position[1]+4.4, label[0], weight='bold', color='#08748c', fontsize=13)
    fig.legend(handles=[Patch(facecolor='#a2a8ad', label='Current blocked voxels (occupied or unknown)'),
                        Patch(facecolor='#199abd', alpha=.35, edgecolor='#08748c', label='Convex-region horizontal sections'),
                        Patch(facecolor='white', edgecolor='#bbbbbb', label='Known free background')],
               loc='lower center', ncol=3, bbox_to_anchor=(.5, .01))
    fig.tight_layout(rect=(0, .055, 1, 1))
    fig.savefig(args.run/'forest_sections.png', dpi=170)
    plt.close(fig)


if __name__ == '__main__':
    main()
