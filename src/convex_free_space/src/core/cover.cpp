#include <convex_free_space/cover.hpp>
#include <convex_free_space/detail/coverage_tracker.hpp>
#include <convex_free_space/detail/region_inflation.hpp>
#include <convex_free_space/detail/seed_sampler.hpp>
#include <firi/sdlp.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace convex_free_space
{
    Result extract(const Grid &grid, const Options &options,
                   const std::function<void(const Result &)> &progress,
                   const std::function<void(const SeedEvent &)> &trace)
    {
        grid.validate();
        if (!std::isfinite(options.target_coverage) || options.target_coverage <= 0 ||
            options.target_coverage > 1 || !std::isfinite(options.max_memory_ratio) ||
            options.max_memory_ratio <= 0 || !std::isfinite(options.grid_bytes_per_voxel) ||
            options.grid_bytes_per_voxel <= 0 || options.iterations < 1 ||
            options.max_regions < 1 || options.max_attempts < 1 || options.seed_candidates < 1 ||
            options.max_seed_draws < 1 ||
            (options.coverage_subdivisions != 1 && options.coverage_subdivisions != 2 &&
             options.coverage_subdivisions != 4) ||
            (options.seed_strategy != "uniform_uncovered" && options.seed_strategy != "rejection" &&
             options.seed_strategy != "clearance_candidates"))
        {
            throw std::invalid_argument("Invalid extraction options");
        }
        sdlp::randomGenerator().seed(std::mt19937_64::default_seed);
        const auto start = std::chrono::steady_clock::now();
        Result result;
        detail::CoverageTracker coverage(grid, options.coverage_subdivisions);
        result.volume_units_per_voxel = coverage.unitsPerVoxel();
        result.grid_bytes = std::ceil(grid.free.size() * options.grid_bytes_per_voxel);
        result.free_voxels =
            coverage.pending().size(); // Fixed denominator for the entire snapshot.
        Eigen::Matrix3Xd obstacles(3, grid.free.size() - result.free_voxels);
        size_t obstacle_index = 0;
        for (size_t i = 0; i < grid.free.size(); ++i)
        {
            if (!grid.free[i])
            {
                obstacles.col(obstacle_index++) = grid.center(i);
            }
        }
        detail::SeedSampler sampler(grid, obstacles, options, coverage.pending());
        result.status = result.free_voxels ? "attempt_limit" : "no_free_space";
        while (result.free_voxels && result.freeSpaceCoverage() + 1e-12 < options.target_coverage &&
               result.attempts < size_t(options.max_attempts))
        {
            if (result.regions.size() >= size_t(options.max_regions))
            {
                result.status = "region_limit";
                break;
            }
            if (sampler.empty())
            {
                result.status = "seed_exhausted";
                break;
            }
            const bool boundary_phase = sampler.boundaryPhase();
            const auto sampling_start = std::chrono::steady_clock::now();
            size_t seed_voxel = 0;
            const bool drawn = sampler.draw(coverage, result, seed_voxel);
            result.sampling_seconds +=
                std::chrono::duration<double>(std::chrono::steady_clock::now() - sampling_start)
                    .count();
            if (!drawn)
            {
                result.status = "sampling_limit";
                break;
            }
            sampler.markUsed(seed_voxel);
            ++result.attempts;
            result.boundary_seed_attempts += boundary_phase;
            auto event = [&](const std::string &decision, size_t gain)
            {
                if (trace)
                {
                    trace({result.attempts, seed_voxel, gain, result.regions.size(), result.planes,
                           storageBytes(result.regions), grid.center(seed_voxel),
                           result.freeSpaceCoverage(),
                           std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
                               .count(),
                           decision, boundary_phase});
                }
            };
            const auto inflation_start = std::chrono::steady_clock::now();
            size_t removed = 0;
            Region candidate =
                detail::inflateRegion(grid, obstacles, grid.center(seed_voxel), options.iterations,
                                      options.prune_redundant_planes, removed, result);
            result.inflation_seconds +=
                std::chrono::duration<double>(std::chrono::steady_clock::now() - inflation_start)
                    .count();
            if (!candidate.planes.rows() || !contains(candidate.planes, candidate.seed))
            {
                ++result.rejected;
                event("invalid_region", 0);
                continue;
            }
            const auto coverage_start = std::chrono::steady_clock::now();
            const detail::CoverageGain gain = coverage.evaluate(candidate.planes);
            result.coverage_update_seconds +=
                std::chrono::duration<double>(std::chrono::steady_clock::now() - coverage_start)
                    .count();
            if (gain.masks.empty())
            {
                ++result.rejected;
                event("no_gain", 0);
                continue;
            }
            // Reserve exactly the next size so the final map capacity is explicit.
            // Budget is checked before mutation, including the retained seed/objects.
            const size_t next_bytes =
                sizeof(result.regions) + (result.regions.size() + 1) * sizeof(Region) +
                (result.planes + candidate.planes.rows()) * 4 * sizeof(double);
            if (next_bytes > options.max_memory_ratio * result.grid_bytes)
            {
                result.status = "memory_budget";
                event("memory_budget", gain.volume_units);
                break;
            }
            result.regions.reserve(result.regions.size() + 1);
            result.planes_removed += removed;
            result.planes += candidate.planes.rows();
            result.regions.push_back(std::move(candidate));
            coverage.accept(gain, result);
            sampler.updateCoverage(result.regions.back().planes, coverage);
            result.map_bytes = storageBytes(result.regions);
            event("accepted", gain.volume_units);
            if (progress)
            {
                progress(result);
            }
        }
        if (result.free_voxels && result.freeSpaceCoverage() + 1e-12 >= options.target_coverage)
        {
            result.status = "target_reached";
        }
        for (size_t i = 0; i < grid.free.size(); ++i)
        {
            if (grid.free[i])
            {
                for (const auto &region : result.regions)
                {
                    if (contains(region.planes, grid.center(i)))
                    {
                        ++result.center_covered_voxels;
                        break;
                    }
                }
            }
        }
        result.map_bytes = storageBytes(result.regions);
        result.seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        return result;
    }
} // namespace convex_free_space
