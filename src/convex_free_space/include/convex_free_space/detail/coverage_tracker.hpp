#pragma once
#include <convex_free_space/cover.hpp>
#include <utility>

namespace convex_free_space::detail
{
    struct CoverageGain
    {
        std::vector<std::pair<size_t, uint64_t>> masks;
        size_t volume_units{0};
    };

    // Tracks the certified union inside known-free cells. Overlaps are counted once.
    class CoverageTracker
    {
    public:
        CoverageTracker(const Grid &grid, int subdivisions);
        const std::vector<size_t> &pending() const;
        size_t unitsPerVoxel() const;
        bool covered(size_t voxel) const;
        uint64_t mask(size_t voxel) const { return volume_masks_[voxel]; }
        size_t remainingUnits(size_t i) const
        {
            return units_per_voxel_ - __builtin_popcountll(volume_masks_[i]);
        }
        CoverageGain evaluate(const Planes &region) const;
        // Exact single-cell contribution, also used by the shortcut rasterizer.
        uint64_t cellMask(const Planes &region, const Vec3 &center, uint64_t known) const;
        void accept(const CoverageGain &gain, Result &result);

    private:
        const Grid &grid_;
        int subdivisions_;
        double sub_resolution_;
        size_t units_per_voxel_;
        uint64_t complete_mask_;
        std::vector<Vec3> offsets_;
        std::vector<uint64_t> volume_masks_;
        std::vector<uint8_t> covered_;
        std::vector<size_t> pending_;
    };
} // namespace convex_free_space::detail
