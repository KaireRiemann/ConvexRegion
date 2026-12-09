# Source and local changes

Source: `/home/diffbot/ros1_ws/corr_gen/src/kr_param_map/param_env/include`
Repository: https://github.com/KumarRobotics/kr_param_map
Local source HEAD: `12dae849e05f28c9fbbcab2b3f18ba793fb536e2`
License: BSD, retained in LICENSE. Original corr_gen files were not modified.

Only kernel change: in `map_utils/map_basics.hpp`, random polyhedron generation
uses `param_env::polyRandomEngine()` instead of constructing an engine from
`std::random_device` inside each call. The wrapper seeds it from `map_seed`.
An explicit `<random>` include was added. All other copied headers are unchanged.
The wrapper calls native `StructMapGenerator::randomUniMapGen`, `getGridMap`,
and `GridMap::isOcc(index)`; it does not reconstruct occupancy from a sparse cloud.
The generator and FIRI are separate executables to avoid two versions of upstream
`geo_utils`/`sdlp` inline definitions sharing a binary.
