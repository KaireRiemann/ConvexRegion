#include <convex_free_space/cover.hpp>
#include <iostream>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <firi/sdlp.hpp>
#include <limits>
using namespace convex_free_space;
void check(bool value, const char *msg)
{
    if (!value)
    {
        throw std::runtime_error(msg);
    }
}
void certify(const Grid &g, const Result &r, const Options &o)
{
    size_t full = 0, units = 0;
    for (const auto &region : r.regions)
    {
        check(contains(region.planes, region.seed), "Seed outside polytope");
        for (size_t i = 0; i < g.free.size(); ++i)
        {
            if (!g.free[i])
            {
                check(separatesVoxel(region.planes, g.center(i), g.resolution / 2),
                      "Blocked/unknown cube not separated");
            }
        }
    }
    const int n = o.coverage_subdivisions;
    for (size_t i = 0; i < g.free.size(); ++i)
    {
        if (g.free[i])
        {
            size_t cell_units = 0;
            for (int x = 0; x < n; ++x)
            {
                for (int y = 0; y < n; ++y)
                {
                    for (int z = 0; z < n; ++z)
                    {
                        const Vec3 center =
                            g.center(i) + g.resolution / n * (Vec3(x, y, z) + Vec3::Constant(.5)) -
                            Vec3::Constant(g.resolution / 2);
                        bool inside = false;
                        for (const auto &region : r.regions)
                        {
                            inside |= contains(region.planes, center, g.resolution / (2 * n));
                        }
                        cell_units += inside;
                    }
                }
            }
            units += cell_units;
            full += (cell_units == size_t(n * n * n));
        }
    }
    const size_t free_count = std::count(g.free.begin(), g.free.end(), uint8_t(1));
    check(r.free_voxels == free_count, "Coverage denominator must contain only free voxels");
    const double expected = free_count ? double(units) / (double(free_count) * n * n * n) : 0;
    check(std::abs(r.freeSpaceCoverage() - expected) < 1e-12,
          "Free-space coverage denominator incorrect");
    check(r.freeSpaceCoverage() == r.coverage(), "Legacy coverage alias changed meaning");
    check(r.freeSpaceCoverage() <= 1, "Overlap counted more than once");
    check(full == r.covered_voxels && units == r.covered_volume_units,
          "Subvoxel union counted incorrectly");
    check(r.regions.empty() || r.memoryRatio() <= o.max_memory_ratio, "Budget exceeded");
}
void checkReuse()
{
    Grid original;
    original.size = {16, 14, 8};
    original.lower = {-1.6, -1.4, 0};
    original.free.assign(16 * 14 * 8, 1);
    for (size_t i = 0; i < original.free.size(); ++i)
    {
        const auto p = original.center(i);
        original.free[i] = !(std::abs(p.x()) < .21 && std::abs(p.y()) < .21);
    }
    Grid open = original;
    std::fill(open.free.begin(), open.free.end(), 1);
    const auto open_cold = extract(open, Options{});
    const auto open_reuse = extractIncremental(open, Options{}, open_cold.regions);
    certify(open, open_reuse, Options{});
    check(open_reuse.coverage() == 1 && open_reuse.attempts == 0 && open_reuse.reused_regions == 1,
          "Unchanged open snapshot needlessly regenerated geometry");
    Grid inserted = open;
    for (size_t i = 0; i < inserted.free.size(); ++i)
    {
        if ((inserted.center(i) - open_cold.regions.front().seed).norm() > 1)
        {
            inserted.free[i] = 0;
            break;
        }
    }
    const auto shrunk = extractIncremental(inserted, Options{}, open_cold.regions);
    certify(inserted, shrunk, Options{});
    check(shrunk.reuse_repair_planes > 0, "New non-seed blocker did not trigger safe clipping");
    for (int subdivisions : {1, 2, 4})
    {
        Options options;
        options.coverage_subdivisions = subdivisions;
        options.seed_strategy = "clearance_candidates";
        auto cold = extract(original, options);
        auto same = extractIncremental(original, options, cold.regions);
        certify(original, same, options);
        check(same.status == "target_reached" && same.reused_regions > 0,
              "Unchanged snapshot did not reuse certified geometry");
        std::vector<Region> bad{cold.regions.front()};
        bad.front().planes(0, 0) = std::numeric_limits<double>::quiet_NaN();
        auto repaired = extractIncremental(original, options, bad);
        certify(original, repaired, options);
        check(repaired.reuse_invalid > 0, "Nonfinite reuse proposal was trusted");
        // Shift by several voxels to simulate missed snapshots; newly entered cells
        // have new occupancy. Unknown is encoded as blocked just like occupied.
        Grid shifted = original;
        shifted.lower.x() += .6;
        for (size_t i = 0; i < shifted.free.size(); ++i)
        {
            const auto p = shifted.center(i);
            shifted.free[i] =
                !(std::abs(p.x()) < .21 && std::abs(p.y()) < .21) && !(p.x() > 1.6 && p.y() > 0);
        }
        auto moved = extractIncremental(shifted, options, same.regions);
        certify(shifted, moved, options);
        auto moved_cold = extract(shifted, options);
        check(moved.status == "target_reached" || moved.coverage() >= moved_cold.coverage(),
              "Fallback reduced coverage below cold baseline");
        for (const auto &region : moved.regions)
        {
            // Independently maximize each axis, verifying clipping even between voxels.
            for (int axis = 0; axis < 3; ++axis)
            {
                for (int sign : {-1, 1})
                {
                    Vec3 c = Vec3::Zero(), optimum;
                    c[axis] = -sign;
                    double value = sdlp::linprog<3>(c, region.planes.leftCols<3>(),
                                                    -region.planes.col(3), optimum);
                    const double bound = sign == 1 ? shifted.upper()[axis] : -shifted.lower[axis];
                    check(std::isfinite(value) && -value <= bound + 1e-8,
                          "Reused polytope escaped current ROI");
                }
            }
        }
        Grid changed = original;
        const Vec3 old_seed = cold.regions.front().seed;
        for (size_t i = 0; i < changed.free.size(); ++i)
        {
            if ((changed.center(i) - old_seed).norm() < .01)
            {
                changed.free[i] = 0;
            }
        }
        auto blocked_seed = extractIncremental(changed, options, {cold.regions.front()});
        certify(changed, blocked_seed, options);
        check(blocked_seed.reuse_invalid > 0, "New blocker inside old region was not rejected");
        Grid all_blocked = original;
        std::fill(all_blocked.free.begin(), all_blocked.free.end(), 0);
        auto none = extractIncremental(all_blocked, options, cold.regions);
        certify(all_blocked, none, options);
        check(none.status == "no_free_space" && none.regions.empty(), "Stale free coverage reused");
        // Tiny budget forces both passes to stop; reuse must not relax either constraint.
        options.max_memory_ratio = .025;
        auto limited = extractIncremental(original, options, cold.regions);
        auto limited_cold = extract(original, options);
        certify(original, limited, options);
        check(limited.coverage() >= limited_cold.coverage() && limited.cold_fallbacks == 1,
              "Budget fallback did not retain better certified result");
        check(limited.seconds >= limited.fallback_seconds && limited.firi_seconds +
                                                                     limited.safety_repair_seconds +
                                                                     limited.plane_prune_seconds <=
                                                                 limited.inflation_seconds + 1e-8,
              "Hierarchical timer/fallback accounting inconsistent");
    }
    std::cout << "REUSE PASS: unchanged, shifted ROI, unknown insertion, nonfinite proposal, "
                 "no-free, coverage/ROI independent audits and budget fallback\n";
}

int main()
{
    try
    {
        checkReuse();
        Grid g;
        g.size = {30, 30, 12};
        g.resolution = .2;
        g.lower = {-3, -3, 0};
        g.free.assign(10800, 1);
        Options o;
        o.grid_bytes_per_voxel = 1;
        o.coverage_subdivisions = 1;
        auto empty = extract(g, o);
        certify(g, empty, o);
        check(empty.status == "target_reached" && empty.coverage() == 1 &&
                  empty.regions.size() == 1,
              "Empty room failed");
        for (size_t i = 0; i < g.free.size(); ++i)
        {
            auto c = g.center(i);
            g.free[i] = !(std::abs(c.x()) < .4 && std::abs(c.y()) < .4);
        }
        auto pillar = extract(g, o);
        certify(g, pillar, o);
        std::cout << pillar.status << " cov=" << pillar.coverage()
                  << " memory=" << pillar.memoryRatio() << " regions=" << pillar.regions.size()
                  << " planes=" << pillar.planes << std::endl;
        check(pillar.status == "target_reached", "Pillar target failed");
        auto again = extract(g, o);
        check(again.planes == pillar.planes && again.covered_voxels == pillar.covered_voxels,
              "Seed reproducibility failed");
        check(again.regions.size() == pillar.regions.size(),
              "Repeated extraction region count mismatch");
        for (size_t i = 0; i < again.regions.size(); ++i)
        {
            check(again.regions[i].planes.isApprox(pillar.regions[i].planes, 0),
                  "Repeated extraction changed halfspaces");
        }
        for (const std::string strategy :
             {"uniform_uncovered", "rejection", "clearance_candidates"})
        {
            Options sampling;
            sampling.seed_strategy = strategy;
            std::vector<size_t> visited;
            std::vector<Region> previous;
            auto sampled = extract(
                g, sampling,
                [&](const Result &r)
                {
                    previous = r.regions;
                },
                [&](const SeedEvent &e)
                {
                    check(g.free[e.voxel], "Sampled a blocked seed");
                    check(std::find(visited.begin(), visited.end(), e.voxel) == visited.end(),
                          "Repeated FIRI seed");
                    visited.push_back(e.voxel);
                    if (!e.boundary_phase)
                    {
                        for (const auto &region : previous)
                        {
                            check(!contains(region.planes, e.seed),
                                  "Exploration seed was already center-covered");
                        }
                    }
                    if (e.decision == "accepted")
                    {
                        check(e.gain > 0, "Accepted zero coverage gain");
                    }
                });
            certify(g, sampled, sampling);
            check(sampled.status == "target_reached", "Seed strategy failed pillar case");
            check(sampled.seed_draws >= sampled.attempts, "Invalid draw accounting");
        }
        for (int subdivision : {1, 2, 4})
        {
            Options volume;
            volume.coverage_subdivisions = subdivision;
            auto fine = extract(g, volume);
            certify(g, fine, volume);
            check(fine.status == "target_reached", "Subvoxel volume target failed");
        }
        // Even 100% of a small free space is less than 80% of the whole map.
        // These cases must still meet an 80% free-space target.
        for (int blocked_columns : {50, 75, 90})
        {
            for (int subdivision : {1, 2, 4})
            {
                Grid dense;
                dense.size = {100, 10, 10};
                dense.resolution = .25;
                dense.free.assign(10000, 0);
                for (size_t i = 0; i < dense.free.size(); ++i)
                {
                    dense.free[i] = dense.center(i).x() >= blocked_columns * dense.resolution;
                }
                Options options;
                options.coverage_subdivisions = subdivision;
                // Isolate coverage normalization from the separate memory budget on this tiny grid.
                options.max_memory_ratio = 10;
                const size_t free_count =
                    std::count(dense.free.begin(), dense.free.end(), uint8_t(1));
                auto result = extract(dense, options,
                                      [&](const Result &progress)
                                      {
                                          check(progress.free_voxels == free_count,
                                                "Free denominator shrank during extraction");
                                      });
                certify(dense, result, options);
                if (result.status != "target_reached")
                {
                    std::cerr << "Dense fixture status=" << result.status
                              << " free_coverage=" << result.freeSpaceCoverage() << std::endl;
                }
                check(result.status == "target_reached" && result.freeSpaceCoverage() >= .8 - 1e-12,
                      "Free-space target was incorrectly evaluated against whole-map volume");
                const double whole_map_fraction =
                    double(result.covered_volume_units) /
                    (dense.free.size() * result.volume_units_per_voxel);
                check(whole_map_fraction < .8,
                      "Regression fixture must distinguish free and whole-map coverage");
                std::cout << "FREE DENOMINATOR PASS blocked=" << blocked_columns
                          << "% subdivisions=" << subdivision
                          << " free_coverage=" << result.freeSpaceCoverage()
                          << " whole_map_fraction=" << whole_map_fraction << '\n';
            }
        }
        Options draw_limit;
        draw_limit.max_seed_draws = 1;
        auto exhausted = extract(g, draw_limit);
        check(exhausted.status == "sampling_limit", "Sampling draw limit failed");
        o.max_memory_ratio = .0001;
        auto budget = extract(g, o);
        check(budget.status == "memory_budget", "Budget termination failed");
        o = Options{};
        o.max_regions = 1;
        auto limited = extract(g, o);
        check(limited.status == "region_limit", "Region termination failed");
        o = Options{};
        o.max_attempts = 1;
        auto attempts = extract(g, o);
        check(attempts.status == "attempt_limit", "Attempt termination failed");
        o = Options{};
        std::fill(g.free.begin(), g.free.end(), 0);
        auto blocked = extract(g, o);
        check(blocked.status == "no_free_space" && blocked.freeSpaceCoverage() == 0,
              "All blocked must not pass a coverage target");
        bool threw = false;
        try
        {
            g.resolution = 0;
            extract(g, o);
        }
        catch (const std::invalid_argument &)
        {
            threw = true;
        }
        check(threw, "Invalid input accepted");
        std::cout << "PASS: empty, pillar, exhaustive voxel separation, union accounting, "
                     "reproducibility, budget/region/attempt limits, all blocked, invalid input\n";
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
