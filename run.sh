#!/usr/bin/env bash
set -euo pipefail
container_name="${ROS_CONTAINER:-ros1_noetic}"
case "${1:-demo}" in
  build)
    docker exec "$container_name" bash -lc 'set -e; source /opt/ros/noetic/setup.bash; cd /root/ws/convex_map_ws; catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DBUILD_ROG_ADAPTER=ON'
    ;;
  build-rog)
    docker exec "$container_name" bash -lc 'set -e; source /opt/ros/noetic/setup.bash; cd /root/ws/convex_map_ws; catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DBUILD_ROG_ADAPTER=ON'
    ;;
  test)
    docker exec "$container_name" bash -lc 'set -e; source /root/ws/convex_map_ws/devel/setup.bash; /root/ws/convex_map_ws/devel/lib/convex_free_space/cover_self_test; python3 /root/ws/convex_map_ws/src/convex_free_space/scripts/benchmark_kr.py'
    ;;
  test-quick)
    docker exec "$container_name" bash -lc 'set -e; source /root/ws/convex_map_ws/devel/setup.bash; /root/ws/convex_map_ws/devel/lib/convex_free_space/cover_self_test; python3 /root/ws/convex_map_ws/src/convex_free_space/scripts/benchmark_kr.py --quick'
    ;;
  test-strict)
    docker exec "$container_name" bash -lc 'set -e; source /root/ws/convex_map_ws/devel/setup.bash; python3 /root/ws/convex_map_ws/src/convex_free_space/scripts/benchmark_kr.py --bytes-per-voxel 1'
    ;;
  smoke)
    docker exec "$container_name" bash -lc 'set -e; source /root/ws/convex_map_ws/devel/setup.bash; python3 /root/ws/convex_map_ws/src/convex_free_space/scripts/smoke_kr.py'
    ;;
  demo)
    if (($#)); then shift; fi
    docker exec -i "$container_name" bash -lc 'set -e; source /root/ws/convex_map_ws/devel/setup.bash; exec roslaunch convex_free_space demo.launch "$@"' bash "$@"
    ;;
  live)
    shift
    docker exec -i "$container_name" bash -lc 'set -e; source /root/ws/convex_map_ws/devel/setup.bash; exec roslaunch convex_free_space live.launch "$@"' bash "$@"
    ;;
  *) echo 'Usage: run.sh {build|build-rog|test|test-quick|test-strict|smoke|demo [scene:=mixed rviz:=true]|live [cloud:=... odom:=...]}'; exit 1;;
esac
