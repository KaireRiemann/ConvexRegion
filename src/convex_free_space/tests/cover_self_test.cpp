#include <convex_free_space/detail/window.hpp>
#include <convex_free_space/detail/halfspace_geometry.hpp>
#include <convex_free_space/detail/region_shortcut.hpp>
#include <convex_free_space/cover.hpp>
#include <iostream>
#include <random>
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
    const int n = o.adaptive_coverage ? o.boundary_subdivisions : o.coverage_subdivisions;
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

void checkShortcut()
{
    Grid g;
    g.resolution = 1;
    g.size = {4, 1, 1};
    g.free.assign(4, 1);
    Options o;
    o.region_shortcut = true;
    auto box = [](double lo, double hi) {
        Region region;
        region.seed = Vec3((lo + hi) / 2, .5, .5);
        region.planes.resize(6, 4);
        region.planes << -1,0,0,lo, 1,0,0,-hi, 0,-1,0,0, 0,1,0,-1,
                          0,0,-1,0, 0,0,1,-1;
        return region;
    };
    for (int sub : {1, 2, 4})
    {
        o.coverage_subdivisions = sub;
        Result bridge;
        // The middle box has zero exclusive volume but is the only
        // positive-volume link. The outer boxes touch on a face.
        bridge.regions = {box(0,2), box(1,3), box(2,4)};
        detail::shortcutRegions(g, o, bridge);
        check(bridge.regions.size()==3 && bridge.shortcut_bridge_skips==1,
              "Shortcut deleted a bridge or counted face contact");
        Result redundant;
        redundant.regions = {box(0,3), box(1,3), box(2,4)};
        redundant.reused_regions = 2;
        Result strict = redundant;
        const size_t before = storageBytes(redundant.regions);
        detail::shortcutRegions(g, o, redundant);
        check(redundant.regions.size()==2 && redundant.planes==12 &&
              redundant.shortcut_removed==1 && redundant.reused_regions==1 &&
              redundant.map_bytes==storageBytes(redundant.regions) &&
              redundant.shortcut_bytes_freed==before-redundant.map_bytes,
              "Shortcut compaction or accounting failed");
        o.shortcut_preserve_double = true;
        detail::shortcutRegions(g,o,strict);
        check(strict.regions.size()==3, "Lost double coverage");
        strict.regions = {box(0,4), box(0,4), box(0,4)};
        detail::shortcutRegions(g,o,strict);
        check(strict.regions.size()==2, "Simultaneous removal lost second owner");
        o.shortcut_preserve_double = false;
    }
    o.coverage_subdivisions = 2;
    Result center;
    // Both cover [0,1]. Only the oblique tip includes the next center.
    // Its extra plane makes it the first candidate for deletion.
    auto tip = box(0,1.6);
    tip.planes.conservativeResize(8,4);
    tip.planes.row(6) << 1, .2, 0, -1.6;
    tip.planes.row(7) << 1, -.2, 0, -1.4;
    center.regions = {tip,box(0,1.4)};
    detail::shortcutRegions(g,o,center);
    check(center.regions.size()==1 && contains(center.regions.front().planes, Vec3(1.5,.5,.5)),
          "Lost a center with no exclusive subcube");
    // Mixed columns with holes and partial witnesses. Check fast-path
    // equivalence before testing non-regression with selection enabled.
    g.size = {12, 10, 9};
    g.lower = {-1.2, -1., -.9};
    g.resolution = .2;
    g.free.resize(g.size.prod());
    o.seed_strategy = "firi_staged";
    o.seed_candidates = 4;
    o.target_coverage = .95;
    for (unsigned int seed = 1; seed <= 5; ++seed)
    {
        std::mt19937 rng(seed);
        for (auto &cell : g.free) cell = (rng() % 100) > seed * 8;
        o.column_separation = o.region_shortcut = false;
        auto original = extract(g, o);
        o.column_separation = true;
        auto fast = extract(g, o);
        check(original.regions.size() == fast.regions.size() &&
              original.coverage() == fast.coverage(), "Column classification changed the result");
        for (size_t j = 0; j < fast.regions.size(); ++j)
            check(fast.regions[j].planes.isApprox(original.regions[j].planes, 0),
                  "Column classification changed planes");
        o.region_shortcut = true;
        o.refill_candidates = 4;
        auto optimized = extract(g, o);
        certifySafety(g, optimized);
        certify(g, optimized, o);
        check(optimized.coverage() >= original.coverage() &&
              optimized.center_covered_voxels >= original.center_covered_voxels &&
              optimized.shortcut_passes <= 1, "Shortcut lost coverage");
    }
    std::cout << "SHORTCUT PASS" << std::endl;
}

void checkAdaptive()
{
    Grid g;
    g.size = {10, 9, 7};
    g.lower = {-1, -.9, -.7};
    g.free.assign(g.size.prod(), 1);
    for (size_t i = 0; i < g.free.size(); ++i)
        g.free[i] = i % 29 && i % 41;
    Options o;
    o.seed_strategy = "firi_staged";
    o.seed_candidates = 4;
    o.adaptive_coverage = o.region_shortcut = true;
    o.refill_candidates = 4;
    o.target_coverage = .9;
    for (int n : {4, 8})
    {
        o.boundary_subdivisions = n;
        for (double budget : {.5, 10.})
        {
            o.max_memory_ratio = budget;
            const auto r = extract(g,o);
            certifySafety(g,r);
            certify(g,r,o);
            check(r.boundary_updates && r.boundary_extra_units &&
                  r.coverage() >= r.base_coverage && r.volume_units_per_voxel == size_t(n*n*n),
                  "Adaptive mask or volume units incorrect");
            check((r.status == "target_reached") == (r.coverage()+1e-12 >= o.target_coverage),
                  "Adaptive status inconsistent");
        }
    }
    std::fill(g.free.begin(),g.free.end(),1);
    certify(g,extract(g,o),o);
    std::fill(g.free.begin(),g.free.end(),0);
    certify(g,extract(g,o),o);
    o.boundary_subdivisions = 16;
    bool invalid = false;
    try { extract(g,o); } catch (const std::invalid_argument &) { invalid = true; }
    check(invalid, "Unsupported adaptive subdivision accepted");
    std::cout << "ADAPTIVE PASS" << std::endl;
}

// Regression from a forest snapshot. The old map passed all in-window
// voxel checks but had no lower x/y bound and produced a 10^15 m vertex.
void checkWindow()
{
    Grid g;
    g.size = {34,34,20};
    g.lower = {-26.,-6.4,0};
    g.free.assign(g.size.prod(),1);
    Result result;
    Region region;
    region.seed = {-25.700000000000003,-3.499999999999999,1.1};
    region.planes.resize(6,4);
    region.planes << 0,0,1,-1.6,
                     0,0,-1,0.4,
                     -0.44721359549995676,0.8944271909999165,0,-8.675943752699155,
                     0,0.894427190999916,0.447213595499958,2.325510696599781,
                     0.4082482904638616,-0.8164965809277268,0.40824829046386296,6.85857127979286,
                     0.9577042613611465,0.15961737689352448,-0.2394260653402868,23.064710961114283;
    result.regions.push_back(region);
    bool rejected = false;
    try { certifySafety(g,result); } catch (const std::runtime_error &) { rejected = true; }
    check(rejected && contains(region.planes,region.seed), "Unbounded output accepted");
    auto &p = result.regions.front().planes;
    const int n = p.rows();
    p.conservativeResize(n+6,4);
    p.bottomRows(6) << 1,0,0,19.2, -1,0,0,-26, 0,1,0,-.4,
                       0,-1,0,-6.4, 0,0,1,-4, 0,0,-1,0;
    certifySafety(g,result);
    Eigen::Matrix3Xd vertices;
    check(detail::windowVertices(g,result.regions.front(),vertices), "Empty bounded mesh");
    for (int i=0; i<vertices.cols(); ++i)
        check(vertices.col(i).allFinite() && contains(p,vertices.col(i)) &&
              (vertices.col(i)-g.upper()).maxCoeff() <= 1e-8 &&
              (g.lower-vertices.col(i)).maxCoeff() <= 1e-8, "Vertex outside ROI");
    std::cout << "WINDOW PASS" << std::endl;
}

void checkHalfspaces()
{
    // Fixed seeds, holes within columns, ties, translations and MVIE continuations.
    Grid g;
    Options o;
    o.max_regions=18;
    o.max_attempts=45;
    o.target_coverage=.9;
    o.max_memory_ratio=8;
    o.seed_candidates=4;
    std::mt19937 rng(29);
    for (int k=0;k<30;++k)
    {
        g.size={6+k%6,7+k%5,1+k%9};
        g.resolution=(k%2) ? .2 : .125;
        g.lower={-5.2+k,0.13-k,-.6};
        g.free.resize(g.size.prod());
        for (auto &cell:g.free) cell=rng()%100>=unsigned(5+3*k);
        g.free[0]=0;
        g.free.back()=1;
        o.iterations=1+k%3;
        o.seed_strategy=k%2 ? "firi_staged" : "clearance_candidates";
        o.column_separation=false;
        const auto reference=extract(g,o);
        o.column_separation=true;
        const auto fast=extract(g,o);
        check(fast.column_rounds && !fast.column_fallbacks && !reference.column_rounds,
              "Column FIRI not exercised");
        check(reference.regions.size()==fast.regions.size() &&
              reference.covered_volume_units==fast.covered_volume_units &&
              reference.map_bytes==fast.map_bytes && reference.status==fast.status,
              "Column FIRI changed the map");
        for (size_t j=0;j<fast.regions.size();++j)
        {
            const auto &a=reference.regions[j], &b=fast.regions[j];
            check(a.seed==b.seed && a.planes.rows()==b.planes.rows() && a.planes==b.planes,
                  "Column FIRI changed seed or plane");
        }
        certifySafety(g,fast);
        certify(g,fast,o);
    }
    for (auto &v:g.free) v=1;
    check(extract(g,o).regions.size()==1,"Free window changed");

    // A small or invalid window must never enter the indexed path.
    Planes bounds=Planes::Zero(6,4), raw;
    bounds.col(3).setConstant(-1);
    Eigen::Matrix3Xd points(3,1);
    points.col(0)=Vec3(.25,0,0);
    const auto columns=detail::blockerColumns(points);
    check(!detail::columnFirstRound(bounds,points,columns,Vec3::Zero(),1e-6,raw),
          "Window tolerance guard missing");
    check(!detail::columnFirstRound(bounds,points,columns,points.col(0),.2,raw),
          "Degenerate seed normalized");
    std::cout<<"COLUMN FIRI PASS"<<std::endl;
}

int main()
{
    try
    {
        checkReuse();
        checkShortcut();
        checkAdaptive();
        checkWindow();
        checkHalfspaces();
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
        // Disconnected thin free layers behind blocked voxels need full-cell fills.
        Grid split;
        split.size = {22, 18, 12};
        split.resolution = .2;
        split.lower = {-2.2, -1.8, -1.2};
        split.free.assign(22*18*12, 0);
        for (size_t i=0; i<split.free.size(); ++i)
        {
            const auto p = split.center(i);
            split.free[i] = (p.x() < .3 && p.y() < 1.2 && p.z() > -.7) ||
                            (p.x() > 1 && std::abs(p.z()) < .2);
        }
        Options staged;
        staged.seed_strategy = "firi_staged";
        staged.seed_candidates = 4;
        staged.target_coverage = .9;
        Options w = staged;
        w.seed_strategy = "w_point";
        w.adaptive_coverage = true;
        const auto cut = extract(split, w);
        check(cut.w_calls && !cut.firi_calls && !cut.mvie_calls && !cut.regions.empty(),
              "Expected only W point cuts");
        certifySafety(split, cut);
        certify(split, cut, w);
        check(cut.memoryRatio() <= w.max_memory_ratio, "W point exceeded the geometry budget");
        const auto repeat = extract(split, w);
        check(repeat.covered_volume_units == cut.covered_volume_units &&
                  repeat.regions.size() == cut.regions.size(), "W changed on an identical snapshot");
        Options controlled = w;
        controlled.seed_strategy = "w_controlled";
        controlled.region_shortcut = true;
        controlled.target_coverage = .99;
        for (int halo : {0, 1, 4})
        {
            controlled.overlap_halo = halo;
            const auto compact = extract(split, controlled);
            certifySafety(split, compact);
            certify(split, compact, controlled);
            check(compact.coverage() >= .99 && compact.w_calls && !compact.firi_calls &&
                  !compact.mvie_calls, "W controlled failed to cover split grid");
            const auto again = extract(split, controlled);
            check(again.covered_volume_units == compact.covered_volume_units &&
                  again.planes == compact.planes, "Controlled coverage changed on replay");
        }
        controlled.overlap_penalty = -1;
        bool invalid = false;
        try { extract(split, controlled); }
        catch (const std::invalid_argument &) { invalid = true; }
        check(invalid, "Negative overlap penalty accepted");
        auto tilted = extract(split, staged);
        certifySafety(split, tilted);
        certify(split, tilted, staged);
        check(!tilted.regions.empty() && tilted.firi_calls > tilted.attempts &&
                  tilted.mvie_calls == 2 * (tilted.firi_calls - tilted.attempts),
              "Staged FIRI failed to refine rejected first passes");
        for (const auto &region : tilted.regions)
        {
            bool slanted = false;
            for (int i = 0; i < region.planes.rows(); ++i)
                slanted |= (region.planes.row(i).head<3>().normalized().cwiseAbs().array()>1e-6).count()>1;
            check(slanted, "Staged FIRI returned an axis-aligned region");
        }
        auto empty_grid = split;
        std::fill(empty_grid.free.begin(), empty_grid.free.end(), 1);
        check(extract(empty_grid, w).coverage() == 1, "W lost the free window");
        auto all_free = extract(empty_grid, staged);
        check(all_free.coverage() == 1 && all_free.regions.size() == 1 && all_free.planes == 6 &&
                  !all_free.firi_calls, "Staged FIRI full-window case failed");
        std::fill(empty_grid.free.begin(), empty_grid.free.end(), 0);
        check(extract(empty_grid, w).regions.empty(), "W crossed unknown cells");
        check(extract(empty_grid, staged).regions.empty(), "Staged FIRI crossed unknown cells");
        staged.max_memory_ratio = .0001;
        check(extract(split, staged).status == "memory_budget", "Staged FIRI bypassed budget");
        std::cout << "STAGED FIRI PASS" << std::endl;
        Options hybrid;
        hybrid.seed_strategy = "hybrid";
        hybrid.seed_candidates = 4;
        hybrid.target_coverage = .99;
        for (int subdivisions : {1,2,4})
        {
            hybrid.coverage_subdivisions = subdivisions;
            auto mixed = extract(split,hybrid);
            certifySafety(split,mixed);
            certify(split,mixed,hybrid);
            check(mixed.coverage() >= .99 && mixed.firi_calls <= 3, "Hybrid fill failed");
            bool anchor = false, island = false;
            for (const auto &region : mixed.regions)
            {
                anchor |= contains(region.planes, Vec3::Zero());
                island |= contains(region.planes, Vec3(1.5,.1,.1));
            }
            check(anchor && island, "Hybrid missed centre or disconnected layer");
        }
        hybrid.max_memory_ratio = .0001;
        check(extract(split,hybrid).status == "memory_budget", "Hybrid bypassed budget");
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
