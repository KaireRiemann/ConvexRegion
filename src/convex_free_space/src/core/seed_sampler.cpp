#include <convex_free_space/detail/seed_sampler.hpp>
#include <algorithm>

namespace convex_free_space::detail
{
    SeedSampler::SeedSampler(const Grid &grid, const Eigen::Matrix3Xd &obstacles,
                             const Options &options, const std::vector<size_t> &free_voxels)
        : grid_(grid), obstacles_(obstacles), options_(options),
          clearance_cache_(grid.free.size(), -1.0), rng_(options.random_seed),
          seed_pool_(free_voxels), exploration_pool_(free_voxels), used_(grid.free.size(), 0),
          center_covered_(grid.free.size(), 0)
    {
    }

    bool SeedSampler::empty() const
    {
        return seed_pool_.empty();
    }
    bool SeedSampler::boundaryPhase() const
    {
        return options_.prefer_uncovered_centers && exploration_pool_.empty();
    }

    double SeedSampler::clearanceSquared(size_t voxel)
    {
        if (clearance_cache_[voxel] >= 0)
            return clearance_cache_[voxel];
        const Vec3 point = grid_.center(voxel);
        const double value =
            std::min((point - grid_.lower).minCoeff(), (grid_.upper() - point).minCoeff());
        double squared = value * value;
        for (int k = 0; k < obstacles_.cols(); ++k)
        {
            const Vec3 delta =
                ((point - obstacles_.col(k)).cwiseAbs() - Vec3::Constant(grid_.resolution / 2))
                    .cwiseMax(0.0);
            squared = std::min(squared, delta.squaredNorm());
        }
        clearance_cache_[voxel] = squared;
        return squared;
    }

    bool SeedSampler::draw(const CoverageTracker &coverage, Result &statistics, size_t &voxel)
    {
        const bool boundary_phase = boundaryPhase();
        const auto &proposals =
            options_.prefer_uncovered_centers && !boundary_phase ? exploration_pool_ : seed_pool_;
        if (options_.seed_strategy == "rejection")
        {
            while (statistics.seed_draws < options_.max_seed_draws)
            {
                ++statistics.seed_draws;
                voxel = std::uniform_int_distribution<size_t>(0, grid_.free.size() - 1)(rng_);
                if (!grid_.free[voxel])
                {
                    ++statistics.obstacle_rejections;
                    continue;
                }
                if (coverage.covered(voxel) || (options_.prefer_uncovered_centers &&
                                                !boundary_phase && center_covered_[voxel]))
                {
                    ++statistics.covered_rejections;
                    continue;
                }
                if (used_[voxel])
                {
                    ++statistics.used_rejections;
                    continue;
                }
                return true;
            }
            return false;
        }
        double best = -1;
        bool drawn = false;
        const int candidates =
            options_.seed_strategy == "clearance_candidates" ? options_.seed_candidates : 1;
        for (int k = 0; k < candidates && statistics.seed_draws < options_.max_seed_draws; ++k)
        {
            ++statistics.seed_draws;
            const size_t proposal =
                proposals[std::uniform_int_distribution<size_t>(0, proposals.size() - 1)(rng_)];
            const double score = candidates == 1 ? 0 : clearanceSquared(proposal);
            if (score > best)
            {
                best = score;
                voxel = proposal;
                drawn = true;
            }
        }
        return drawn;
    }

    void SeedSampler::markUsed(size_t voxel)
    {
        // Repeating a deterministic failed seed cannot improve a shrinking uncovered set.
        used_[voxel] = 1;
        seed_pool_.erase(std::remove(seed_pool_.begin(), seed_pool_.end(), voxel),
                         seed_pool_.end());
        exploration_pool_.erase(
            std::remove(exploration_pool_.begin(), exploration_pool_.end(), voxel),
            exploration_pool_.end());
    }

    void SeedSampler::updateCoverage(const Planes &region, const CoverageTracker &coverage)
    {
        exploration_pool_.erase(std::remove_if(exploration_pool_.begin(), exploration_pool_.end(),
                                               [&](size_t voxel)
                                               {
                                                   if (contains(region, grid_.center(voxel)))
                                                   {
                                                       center_covered_[voxel] = 1;
                                                       return true;
                                                   }
                                                   return false;
                                               }),
                                exploration_pool_.end());
        seed_pool_.erase(std::remove_if(seed_pool_.begin(), seed_pool_.end(),
                                        [&](size_t voxel)
                                        {
                                            return coverage.covered(voxel);
                                        }),
                         seed_pool_.end());
    }
} // namespace convex_free_space::detail
