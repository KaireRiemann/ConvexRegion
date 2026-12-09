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

## Acknowledgements

- [FIRI / GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) for the convex region inflation implementation and geometry utilities.
- [MARSIM](https://github.com/hku-mars/MARSIM) for the LiDAR simulation framework.
