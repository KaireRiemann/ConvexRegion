#pragma once
#include <convex_free_space/detail/region_inflation.hpp>

namespace convex_free_space::detail
{
    // First-pass candidates are relative to a *grid-center* seed, before MVIE.
    // The warm start uses raw center planes. Whole-cube support is applied
    // once by inflateRegion. Fall back to direct scanning on numerical failure.
    bool columnFirstRound(const Planes &bounds, const Eigen::Matrix3Xd &points,
                          const Columns &columns, const Vec3 &seed, double resolution,
                          Planes &raw);
}
