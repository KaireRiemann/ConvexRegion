#include <convex_free_space/detail/coverage_tracker.hpp>
#include <algorithm>

namespace convex_free_space::detail
{
    CoverageTracker::CoverageTracker(const Grid &grid, int subdivisions)
        : grid_(grid), subdivisions_(subdivisions), sub_resolution_(grid.resolution / subdivisions),
          units_per_voxel_(subdivisions * subdivisions * subdivisions),
          complete_mask_(units_per_voxel_ == 64 ? UINT64_MAX
                                                : ((uint64_t(1) << units_per_voxel_) - 1)),
          volume_masks_(grid.free.size(), 0), covered_(grid.free.size(), 0)
    {
        for (int x = 0; x < subdivisions; ++x)
        {
            for (int y = 0; y < subdivisions; ++y)
            {
                for (int z = 0; z < subdivisions; ++z)
                {
                    offsets_.push_back(sub_resolution_ * (Vec3(x, y, z) + Vec3::Constant(.5)) -
                                       Vec3::Constant(grid.resolution / 2));
                }
            }
        }
        for (size_t i = 0; i < grid.free.size(); ++i)
        {
            if (grid.free[i])
            {
                pending_.push_back(i);
            }
        }
    }

    const std::vector<size_t> &CoverageTracker::pending() const
    {
        return pending_;
    }
    size_t CoverageTracker::unitsPerVoxel() const
    {
        return units_per_voxel_;
    }
    bool CoverageTracker::covered(size_t voxel) const
    {
        return covered_[voxel];
    }

    uint64_t CoverageTracker::cellMask(const Planes &region, const Vec3 &center, uint64_t known) const
    {
        uint64_t mask = 0;
        if (contains(region, center, grid_.resolution / 2))
        {
            mask = complete_mask_;
        }
        else if (subdivisions_ > 1)
        {
            // A separating face rules out every subvoxel of this free cell.
            if (separatesVoxel(region, center, grid_.resolution / 2))
            {
                return 0;
            }
            for (size_t k = 0; k < offsets_.size(); ++k)
            {
                if (!(known & (uint64_t(1) << k)) &&
                    contains(region, center + offsets_[k], sub_resolution_ / 2))
                {
                    mask |= uint64_t(1) << k;
                }
            }
        }
        mask &= ~known;
        return mask;
    }

    CoverageGain CoverageTracker::evaluate(const Planes &region) const
    {
        CoverageGain gain;
        for (const size_t voxel : pending_)
        {
            const Vec3 center = grid_.center(voxel);
            const uint64_t mask = cellMask(region, center, volume_masks_[voxel]);
            if (mask)
            {
                gain.masks.emplace_back(voxel, mask);
                gain.volume_units += __builtin_popcountll(mask);
            }
        }
        return gain;
    }

    void CoverageTracker::accept(const CoverageGain &gain, Result &result)
    {
        for (const auto &entry : gain.masks)
        {
            const size_t voxel = entry.first;
            volume_masks_[voxel] |= entry.second;
            if (volume_masks_[voxel] == complete_mask_)
            {
                covered_[voxel] = 1;
                ++result.covered_voxels;
            }
        }
        result.covered_volume_units += gain.volume_units;
        pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
                                      [this](size_t voxel)
                                      {
                                          return covered_[voxel];
                                      }),
                       pending_.end());
    }
} // namespace convex_free_space::detail
