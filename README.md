# ConvexRegion

ConvexRegion is a ROS 1 Noetic workspace for extracting convex free-space regions from voxel maps using FIRI. It supports static generated environments and online local mapping with MARSIM and ROG-Map, with visualization in RViz.

## Build

Run from the workspace root in a ROS Noetic environment:

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DBUILD_ROG_ADAPTER=ON
source devel/setup.bash
```

## Run

Static map demo:

```bash
roslaunch convex_free_space demo.launch scene:=mixed target_coverage:=0.8
```

Online MARSIM demo (default local window: 7 × 7 × 4 m):

```bash
mkdir -p maps
python3 src/convex_free_space/scripts/prepare_marsim.py
roslaunch convex_free_space marsim_online.launch target_coverage:=0.8 speed:=1.0
```

The preparation step uses the bundled map and requires NumPy, SciPy, and PyYAML. MARSIM requires an OpenGL-capable display. Both launch files start RViz; add `rviz:=false` to disable it. `target_coverage` specifies the desired coverage of known free space.

Fixed-input performance comparisons and cross-frame region reuse are described in
[the replay guide](src/convex_free_space/REPLAY.md); measured results and limitations
are in [the benchmark report](src/convex_free_space/REPLAY_RESULTS.md).
Reuse is opt-in (`reuse_regions:=true`) because cold fallback increases tail latency.
Record snapshots with
`benchmark_marsim.py --record-snapshots --cold`, then run `benchmark_replay.py`
against that bag to compare identical inputs and independently audit coverage.

Deferred performance work: [CFS-001: obstacle-separation witness maintenance](src/convex_free_space/issues/001-obstacle-separation-witness-cost.md).

The imported real_planner `forest.pcd` scene, reproducible launch commands, and
measured extraction results are in [the forest scene report](src/convex_free_space/REAL_FOREST.md).

## Acknowledgements

- [FIRI / GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) for the convex region inflation implementation and geometry utilities.
- [MARSIM](https://github.com/hku-mars/MARSIM) for the LiDAR simulation framework.

## Stable FIRI extraction

The forest launch uses a single nearest-plane rule with a column index for the first round and compact active sets for subsequent rounds. The shared [configuration](src/convex_free_space/config/cover_stable.yaml) and [desktop validation report](src/convex_free_space/issues/011-firi-stable.md) describe the 90% coverage target and 50% geometry budget. Rebuild all dependent targets after changing the C++ headers.
