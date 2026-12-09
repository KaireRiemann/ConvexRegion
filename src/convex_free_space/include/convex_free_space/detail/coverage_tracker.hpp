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
        CoverageGain evaluate(const Planes &region) const;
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
