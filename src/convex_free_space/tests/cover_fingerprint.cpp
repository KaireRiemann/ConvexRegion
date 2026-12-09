// Deterministic semantic fingerprint for layout/refactoring regressions.
// Timings are deliberately excluded; geometry and seed decisions are compared exactly.
#include <convex_free_space/cover.hpp>
#include <iostream>
#include <iomanip>
#include <cmath>
using namespace convex_free_space;
int main()
{
    std::cout << std::hexfloat;
    for (int scene = 0; scene < 6; ++scene)
    {
        Grid grid;
        grid.size = {14, 12, 8};
        grid.lower = {-1.4, -1.2, 0};
        grid.resolution = 0.2;
        grid.free.assign(14 * 12 * 8, 1);
        for (size_t i = 0; i < grid.free.size(); ++i)
        {
            const auto p = grid.center(i);
            if (scene == 1)
            {
                grid.free[i] = !(std::abs(p.x()) < .3 && std::abs(p.y()) < .3);
            }
            if (scene == 2)
            {
                grid.free[i] = !(std::abs(p.x()) < .2 && p.y() > -.6) && p.x() < 1;
            }
            if (scene == 3)
            {
                grid.free[i] = i % 17 != 0 && i % 29 != 0;
            }
            if (scene == 4)
            {
                grid.free[i] = p.x() > .8;
            }
            if (scene == 5)
            {
                grid.free[i] = false;
            }
        }
        for (const std::string strategy :
             {"uniform_uncovered", "rejection", "clearance_candidates"})
        {
            for (int subdivisions : {1, 2, 4})
            {
                Options options;
                options.seed_strategy = strategy;
                options.coverage_subdivisions = subdivisions;
                options.max_memory_ratio = scene == 3 ? .05 : 2;
                options.prefer_uncovered_centers = scene != 4;
                options.prune_redundant_planes = scene != 4;
                options.max_regions = 70;
                options.max_attempts = 90;
                std::cout << "CASE " << scene << ' ' << strategy << ' ' << subdivisions << '\n';
                const Result result =
                    extract(grid, options, {},
                            [](const SeedEvent &event)
                            {
                                std::cout << "SEED " << event.attempt << ' ' << event.voxel << ' '
                                          << event.gain << ' ' << event.regions << ' '
                                          << event.planes << ' ' << event.geometry_bytes << ' '
                                          << event.coverage << ' ' << event.decision << ' '
                                          << event.boundary_phase << '\n';
                            });
                std::cout << "RESULT " << result.status << ' ' << result.free_voxels << ' '
                          << result.covered_voxels << ' ' << result.center_covered_voxels << ' '
                          << result.covered_volume_units << ' ' << result.volume_units_per_voxel
                          << ' ' << result.attempts << ' ' << result.rejected << ' '
                          << result.planes << ' ' << result.map_bytes << ' ' << result.grid_bytes
                          << ' ' << result.planes_removed << ' ' << result.boundary_seed_attempts
                          << ' ' << result.seed_draws << ' ' << result.obstacle_rejections << ' '
                          << result.covered_rejections << ' ' << result.used_rejections << '\n';
                for (const auto &region : result.regions)
                {
                    std::cout << "REGION " << region.seed.transpose() << '\n';
                    for (int row = 0; row < region.planes.rows(); ++row)
                    {
                        for (int col = 0; col < 4; ++col)
                        {
                            std::cout << region.planes(row, col) << (col == 3 ? '\n' : ' ');
                        }
                    }
                }
            }
        }
    }
}
