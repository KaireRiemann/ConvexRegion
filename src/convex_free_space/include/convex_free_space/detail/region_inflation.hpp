#pragma once
#include <convex_free_space/cover.hpp>
namespace convex_free_space::detail
{
    // FIRI expansion followed by whole-voxel safety repair and optional plane pruning.
    Region inflateRegion(const Grid &grid, const Eigen::Matrix3Xd &obstacles, const Vec3 &seed,
                         int iterations, bool prune_planes, size_t &removed_planes, Result &timing);
} // namespace convex_free_space::detail
