#pragma once
#include <convex_free_space/cover.hpp>
namespace convex_free_space::detail
{
    // Half-open spans in the original blocker order. Fixed x,y and sorted z.
    struct Column { int begin, end; };
    using Columns = std::vector<Column>;
    Columns blockerColumns(const Eigen::Matrix3Xd &obstacles);

    // Pre-separated solid voxel planes bypass FIRI and its center-to-cube offset.
    Region inflateRegion(const Grid &grid, const Eigen::Matrix3Xd &obstacles, const Vec3 &seed,
                         int iterations, bool prune_planes, size_t &removed_planes, Result &timing,
                         Planes *first_round = nullptr, const Columns *columns = nullptr,
                         const Planes *voxel_planes = nullptr);
} // namespace convex_free_space::detail
