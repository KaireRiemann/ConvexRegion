#include <convex_free_space/cover.hpp>
#include <convex_free_space/detail/coverage_tracker.hpp>
#include <convex_free_space/detail/region_inflation.hpp>
#include <convex_free_space/detail/seed_sampler.hpp>
#include <firi/sdlp.hpp>
#include <convex_free_space/detail/timing.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace convex_free_space
{
    Result extract(const Grid &grid, const Options &options,
                   const std::function<void(const Result &)> &progress,
                   const std::function<void(const SeedEvent &)> &trace,
                   const std::vector<Region> &previous_regions)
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
        result.initialization_seconds = detail::elapsed(start);
        result.status = result.free_voxels ? "attempt_limit" : "no_free_space";
        // Rank by approximate current free coverage per byte, so freshly generated
        // large regions are not forever stuck behind small historical remnants.
        // Samples affect ordering only; acceptance uses exact certified marginal gain.
        std::vector<std::pair<double, size_t>> reuse_order;
        const size_t ranking_samples =
            previous_regions.empty() ? 0 : std::min(size_t(512), coverage.pending().size());
        {
            detail::ScopedTimer timer(result.reuse_ranking_seconds);
            std::vector<Vec3> samples;
            const auto &free = coverage.pending();
            const size_t count = ranking_samples;
            for (size_t k = 0; k < count; ++k)
            {
                samples.push_back(grid.center(free[k * free.size() / count]));
            }
            for (size_t i = 0; i < previous_regions.size(); ++i)
            {
                const auto &region = previous_regions[i];
                size_t hits = 0;
                if (region.planes.rows() && region.planes.allFinite())
                {
                    for (const auto &point : samples)
                    {
                        hits += contains(region.planes, point);
                    }
                }
                const size_t bytes = sizeof(Region) + region.planes.size() * sizeof(double);
                reuse_order.emplace_back(double(hits) / bytes, i);
            }
            std::stable_sort(reuse_order.begin(), reuse_order.end(),
                             [](const auto &a, const auto &b)
                             {
                                 return a.first > b.first;
                             });
        }
        const double reuse_budget = options.max_memory_ratio * result.grid_bytes;
        const size_t reuse_limit =
            std::min(size_t(16), std::max(size_t(1), previous_regions.size() / 2));
        // Previous geometry is a proposal only: no prior safety/coverage state is trusted.
        for (const auto &ranked : reuse_order)
        {
            const auto &previous = previous_regions[ranked.second];
            if (!result.free_voxels ||
                result.freeSpaceCoverage() + 1e-12 >= options.target_coverage ||
                result.regions.size() >= size_t(options.max_regions) ||
                result.reused_regions >= reuse_limit)
            {
                break;
            }
            ++result.reuse_considered;
            if (!previous.planes.rows() || !previous.planes.allFinite() ||
                !previous.seed.allFinite())
            {
                ++result.reuse_invalid;
                continue;
            }
            // Cheap proposal filter only: do not spend a full voxel scan on a
            // region whose sampled standalone yield is already below the threshold.
            if (ranked.first * reuse_budget < ranking_samples * options.target_coverage)
            {
                ++result.reuse_low_gain;
                continue;
            }
            Region candidate;
            {
                detail::ScopedTimer timer(result.reuse_clip_seconds);
                candidate = previous;
                // A seed outside the current ROI is conservatively discarded. This avoids
                // introducing a new LP simply to relocate seeds of clipped slivers.
                if (!candidate.planes.rows() || !candidate.planes.allFinite() ||
                    !candidate.seed.allFinite() ||
                    (candidate.seed.array() < grid.lower.array()).any() ||
                    (candidate.seed.array() > grid.upper().array()).any() ||
                    !contains(candidate.planes, candidate.seed))
                {
                    ++result.reuse_invalid;
                    continue;
                }
                // Intersect with six current bounds. Merge exact axis-aligned faces so
                // repeated ROI clipping cannot accumulate six planes every frame.
                for (int axis = 0; axis < 3; ++axis)
                {
                    for (int sign : {-1, 1})
                    {
                        Eigen::Vector4d plane = Eigen::Vector4d::Zero();
                        plane[axis] = sign;
                        plane[3] = sign == 1 ? -grid.upper()[axis] : grid.lower[axis];
                        bool merged = false;
                        for (int j = 0; j < candidate.planes.rows(); ++j)
                        {
                            if ((candidate.planes.row(j).head<3>().transpose() - plane.head<3>())
                                    .squaredNorm() == 0)
                            {
                                candidate.planes(j, 3) = std::max(candidate.planes(j, 3), plane[3]);
                                merged = true;
                                break;
                            }
                        }
                        if (!merged)
                        {
                            const int row = candidate.planes.rows();
                            candidate.planes.conservativeResize(row + 1, 4);
                            candidate.planes.row(row) = plane.transpose();
                        }
                    }
                }
            }
            bool safe = true;
            {
                detail::ScopedTimer timer(result.reuse_validation_seconds);
                for (int j = 0; j < obstacles.cols(); ++j)
                {
                    if (!separatesVoxel(candidate.planes, obstacles.col(j), grid.resolution / 2))
                    {
                        // Reuse the same whole-cube separator as fresh inflation.
                        // Adding a face only shrinks the region, so already checked
                        // blockers remain separated. A newly blocked seed invalidates it.
                        const Vec3 center = obstacles.col(j);
                        const Vec3 near =
                            candidate.seed.cwiseMax(center - Vec3::Constant(grid.resolution / 2))
                                .cwiseMin(center + Vec3::Constant(grid.resolution / 2));
                        Vec3 normal = near - candidate.seed;
                        if (normal.norm() < 1e-10)
                        {
                            safe = false;
                            break;
                        }
                        normal.normalize();
                        Eigen::Vector4d face;
                        face.head<3>() = normal;
                        face[3] = -normal.dot(near);
                        bool merged = false;
                        for (int row = 0; row < candidate.planes.rows(); ++row)
                        {
                            if ((candidate.planes.row(row).head<3>().transpose() - normal)
                                    .squaredNorm() == 0)
                            {
                                candidate.planes(row, 3) =
                                    std::max(candidate.planes(row, 3), face[3]);
                                merged = true;
                                break;
                            }
                        }
                        if (!merged)
                        {
                            const int row = candidate.planes.rows();
                            candidate.planes.conservativeResize(row + 1, 4);
                            candidate.planes.row(row) = face.transpose();
                        }
                        ++result.reuse_repair_planes;
                    }
                }
            }
            if (!safe)
            {
                ++result.reuse_invalid;
                continue;
            }
            detail::CoverageGain gain;
            {
                detail::ScopedTimer timer(result.coverage_update_seconds);
                gain = coverage.evaluate(candidate.planes);
            }
            if (gain.masks.empty())
            {
                ++result.reuse_no_gain;
                continue;
            }
            // Reuse only regions whose marginal certified volume per byte is at
            // least the density required by the current budget. Otherwise small clipped
            // remnants consume the budget before fresh seeds can cover new space.
            const size_t region_bytes = sizeof(Region) + candidate.planes.size() * sizeof(double);
            const double budget = reuse_budget;
            const double target_units =
                options.target_coverage * result.free_voxels * result.volume_units_per_voxel;
            if (double(gain.volume_units) * budget < target_units * region_bytes)
            {
                ++result.reuse_low_gain;
                continue;
            }
            const size_t next_bytes =
                sizeof(result.regions) + (result.regions.size() + 1) * sizeof(Region) +
                (result.planes + candidate.planes.rows()) * 4 * sizeof(double);
            if (next_bytes > options.max_memory_ratio * result.grid_bytes)
            {
                ++result.reuse_budget_skipped;
                continue;
            }
            result.regions.reserve(result.regions.size() + 1);
            result.planes += candidate.planes.rows();
            result.regions.push_back(std::move(candidate));
            ++result.reused_regions;
            {
                detail::ScopedTimer timer(result.coverage_commit_seconds);
                coverage.accept(gain, result);
            }
            {
                detail::ScopedTimer timer(result.seed_maintenance_seconds);
                sampler.updateCoverage(result.regions.back().planes, coverage);
            }
            result.map_bytes = storageBytes(result.regions);
            if (progress)
            {
                progress(result);
            }
        }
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
            {
                detail::ScopedTimer timer(result.seed_maintenance_seconds);
                sampler.markUsed(seed_voxel);
            }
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
            {
                detail::ScopedTimer timer(result.coverage_commit_seconds);
                coverage.accept(gain, result);
            }
            {
                detail::ScopedTimer timer(result.seed_maintenance_seconds);
                sampler.updateCoverage(result.regions.back().planes, coverage);
            }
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
        const auto center_start = detail::Clock::now();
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
        result.center_count_seconds = detail::elapsed(center_start);
        result.map_bytes = storageBytes(result.regions);
        result.seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        return result;
    }
    Result extractIncremental(const Grid &grid, const Options &options,
                              const std::vector<Region> &previous_regions, bool cold_fallback)
    {
        const auto start = detail::Clock::now();
        Result incremental = extract(grid, options, {}, {}, previous_regions);
        if (!cold_fallback || !incremental.reuse_considered ||
            incremental.status == "target_reached" || !incremental.free_voxels)
        {
            return incremental;
        }
        const auto fallback_start = detail::Clock::now();
        Result cold = extract(grid, options);
        const double fallback_seconds = detail::elapsed(fallback_start);
        const bool use_cold = cold.covered_volume_units > incremental.covered_volume_units ||
                              (cold.covered_volume_units == incremental.covered_volume_units &&
                               cold.map_bytes < incremental.map_bytes);
        Result &selected = use_cold ? cold : incremental;
        const Result &other = use_cold ? incremental : cold;
        selected.sampling_seconds += other.sampling_seconds;
        selected.inflation_seconds += other.inflation_seconds;
        selected.coverage_update_seconds += other.coverage_update_seconds;
        selected.firi_seconds += other.firi_seconds;
        selected.safety_repair_seconds += other.safety_repair_seconds;
        selected.plane_prune_seconds += other.plane_prune_seconds;
        selected.initialization_seconds += other.initialization_seconds;
        selected.seed_maintenance_seconds += other.seed_maintenance_seconds;
        selected.coverage_commit_seconds += other.coverage_commit_seconds;
        selected.center_count_seconds += other.center_count_seconds;
        selected.reuse_clip_seconds += other.reuse_clip_seconds;
        selected.reuse_ranking_seconds += other.reuse_ranking_seconds;
        selected.reuse_validation_seconds += other.reuse_validation_seconds;
        selected.firi_transform_seconds += other.firi_transform_seconds;
        selected.firi_halfspace_seconds += other.firi_halfspace_seconds;
        selected.firi_mvie_seconds += other.firi_mvie_seconds;
        selected.mvie_lp_seconds += other.mvie_lp_seconds;
        selected.mvie_lbfgs_seconds += other.mvie_lbfgs_seconds;
        selected.prune_witness_seconds += other.prune_witness_seconds;
        selected.prune_lp_seconds += other.prune_lp_seconds;
        selected.firi_calls += other.firi_calls;
        selected.mvie_calls += other.mvie_calls;
        selected.prune_lp_calls += other.prune_lp_calls;

        // Reuse diagnostics describe the attempted reuse pass; retained count describes output.
        if (use_cold)
        {
            selected.reuse_considered = incremental.reuse_considered;
            selected.reuse_invalid = incremental.reuse_invalid;
            selected.reuse_no_gain = incremental.reuse_no_gain;
            selected.reuse_budget_skipped = incremental.reuse_budget_skipped;
            selected.reuse_low_gain = incremental.reuse_low_gain;
            selected.reuse_repair_planes = incremental.reuse_repair_planes;
        }
        selected.cold_fallbacks = 1;
        selected.fallback_seconds = fallback_seconds;
        selected.seconds = detail::elapsed(start);
        return std::move(selected);
    }

    void certifySafety(const Grid &grid, const Result &result)
    {
        for (const auto &region : result.regions)
        {
            if (!region.planes.rows() || !region.planes.allFinite() || !region.seed.allFinite() ||
                !contains(region.planes, region.seed))
            {
                throw std::runtime_error("Invalid region certificate");
            }
            for (size_t i = 0; i < grid.free.size(); ++i)
            {
                if (!grid.free[i] &&
                    !separatesVoxel(region.planes, grid.center(i), grid.resolution / 2))
                {
                    throw std::runtime_error("Voxel safety certificate failed");
                }
            }
        }
    }
} // namespace convex_free_space
