#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
namespace convex_free_space
{
    using Vec3 = Eigen::Vector3d;
    using Planes = Eigen::Matrix<double, Eigen::Dynamic, 4>;
    // Unknown and occupied voxels are both blocked. Coordinates are cell centers.
    struct Grid
    {
        Vec3 lower{Vec3::Zero()};
        Eigen::Vector3i size{Eigen::Vector3i::Zero()};
        double resolution{0.2};
        std::vector<uint8_t> free;
        Vec3 center(size_t i) const;
        Vec3 upper() const
        {
            return lower + resolution * size.cast<double>();
        }
        void validate() const;
    };

    struct Region
    {
        Planes planes;
        Vec3 seed;
    };

    struct Options
    {
        // Fraction of known free volume; occupied and unknown cells are excluded.
        double target_coverage{0.8};
        double max_memory_ratio{0.5};
        // Float probability-grid payload; metrics also report the uint8 baseline.
        double grid_bytes_per_voxel{4.0};
        int max_regions{500};
        int max_attempts{3000};
        int iterations{3};
        uint32_t random_seed{42};
        std::string seed_strategy{"uniform_uncovered"};
        int seed_candidates{16};
        int coverage_subdivisions{2}; // 1, 2, or 4: exact union of certified subvoxel cubes
        bool prune_redundant_planes{true};
        bool prefer_uncovered_centers{true};
        size_t max_seed_draws{1000000};
    };

    struct Result
    {
        std::vector<Region> regions;
        size_t free_voxels{0};
        size_t covered_voxels{0};
        size_t center_covered_voxels{0};
        size_t covered_volume_units{0};
        size_t volume_units_per_voxel{1};
        size_t attempts{0};
        size_t rejected{0};
        size_t planes{0};
        size_t map_bytes{0};
        size_t grid_bytes{0};
        size_t planes_removed{0};
        size_t boundary_seed_attempts{0};
        size_t seed_draws{0};
        size_t obstacle_rejections{0};
        size_t covered_rejections{0};
        size_t used_rejections{0};
        double seconds{0};
        double sampling_seconds{0};
        double inflation_seconds{0};
        double coverage_update_seconds{0};
        double firi_seconds{0};
        double safety_repair_seconds{0};
        double plane_prune_seconds{0};
        std::string status;
        // Certified union volume inside free cells / all free-cell volume.
        // free_voxels is the initial snapshot count, never the remaining seed pool.
        double freeSpaceCoverage() const
        {
            return free_voxels ? double(covered_volume_units) /
                                     (double(free_voxels) * volume_units_per_voxel)
                               : 0;
        }
        double coverage() const
        {
            return freeSpaceCoverage();
        } // compatibility alias
        double memoryRatio() const
        {
            return grid_bytes ? double(map_bytes) / grid_bytes : 0;
        }
    };

    bool contains(const Planes &h, const Vec3 &p, double half_voxel = 0);
    bool separatesVoxel(const Planes &h, const Vec3 &p, double half_voxel);
    size_t storageBytes(const std::vector<Region> &regions);
    struct SeedEvent
    {
        size_t attempt;
        size_t voxel;
        size_t gain;
        size_t regions;
        size_t planes;
        size_t geometry_bytes;
        Vec3 seed;
        double coverage;
        double elapsed_seconds;
        std::string decision;
        bool boundary_phase;
    };

    Result extract(const Grid &grid, const Options &options,
                   const std::function<void(const Result &)> &progress = {},
                   const std::function<void(const SeedEvent &)> &trace = {});
} // namespace convex_free_space
