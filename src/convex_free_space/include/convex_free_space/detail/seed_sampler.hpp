#pragma once
#include <convex_free_space/detail/coverage_tracker.hpp>
#include <random>

namespace convex_free_space::detail
{
    // First explores uncovered centers, then retries remaining volume with unused seeds.
    class SeedSampler
    {
    public:
        SeedSampler(const Grid &grid, const Eigen::Matrix3Xd &obstacles, const Options &options,
                    const std::vector<size_t> &free_voxels);
        bool empty() const;
        bool boundaryPhase() const;
        bool draw(const CoverageTracker &coverage, Result &statistics, size_t &voxel);
        void markUsed(size_t voxel);
        void updateCoverage(const Planes &region, const CoverageTracker &coverage);

    private:
        double clearanceSquared(size_t voxel);
        const Grid &grid_;
        const Eigen::Matrix3Xd &obstacles_;
        const Options &options_;
        std::vector<double> clearance_cache_; // Per snapshot, never carried to the next grid.
        std::mt19937 rng_;
        std::vector<size_t> seed_pool_, exploration_pool_;
        std::vector<uint8_t> used_, center_covered_;
    };
} // namespace convex_free_space::detail
