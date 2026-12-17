#include <convex_free_space/detail/region_shortcut.hpp>
#include <convex_free_space/detail/coverage_tracker.hpp>
#include <convex_free_space/detail/timing.hpp>
#include <algorithm>
#include <numeric>

namespace convex_free_space::detail
{
    namespace
    {
        struct Owner
        {
            size_t index;
            uint64_t mask;
        };

        // A vertex is removable iff its surviving neighbors can reach one
        // another without it. This also works for disconnected input graphs.
        bool bypasses(size_t skip, const std::vector<std::vector<size_t>> &edges,
                      const std::vector<uint8_t> &live)
        {
            std::vector<size_t> queue;
            for (size_t j : edges[skip])
                if (live[j])
                {
                    queue.push_back(j);
                    break;
                }
            if (queue.empty())
                return false;
            std::vector<uint8_t> seen(live.size());
            seen[skip] = seen[queue[0]] = 1;
            for (size_t k = 0; k < queue.size(); ++k)
                for (size_t j : edges[queue[k]])
                    if (live[j] && !seen[j])
                    {
                        seen[j] = 1;
                        queue.push_back(j);
                    }
            for (size_t j : edges[skip])
                if (live[j] && !seen[j])
                    return false;
            return true;
        }
    }

    void shortcutRegions(const Grid &grid, const Options &options, Result &r)
    {
        const size_t n = r.regions.size();
        if (n < 2)
            return;
        ScopedTimer timer(r.shortcut_seconds);
        ++r.shortcut_passes;
        // This tracker stays empty. Marginal gains recorded during extraction
        // cannot identify which later regions replace an earlier region.
        CoverageTracker all(grid, options.coverage_subdivisions);
        std::vector<std::vector<std::pair<size_t, uint64_t>>> footprints(n);
        std::vector<Vec3> points;
        std::vector<std::pair<size_t,size_t>> columns;
        points.reserve(all.pending().size());
        for (size_t cell : all.pending())
        {
            const Vec3 point = grid.center(cell);
            if (points.empty() || point.x() != points.back().x() || point.y() != points.back().y())
                columns.emplace_back(points.size(), points.size());
            ++columns.back().second;
            points.push_back(point);
        }
        std::vector<std::vector<Owner>> owners(grid.free.size());
        std::vector<std::vector<size_t>> edges(n), centers(n);
        std::vector<size_t> center_count(grid.free.size()), last_edge(n, n);
        for (size_t i = 0; i < n; ++i)
        {
            const auto &planes = r.regions[i].planes;
            // Conservative column rejection. Only skip a column if one face
            // puts its entire set of free cubes strictly outside the region.
            const Eigen::VectorXd support =
                .5 * grid.resolution * planes.leftCols<3>().cwiseAbs().rowwise().sum();
            for (const auto &[begin, end] : columns)
            {
                bool outside = false;
                for (int k = 0; k < planes.rows(); ++k)
                {
                    const Vec3 &point = points[planes(k,2) < 0 ? end - 1 : begin];
                    if (planes.row(k).head<3>().dot(point) + planes(k,3) - support[k] > 1e-8)
                    {
                        outside = true;
                        break;
                    }
                }
                if (outside) continue;
                for (size_t j = begin; j < end; ++j)
                {
                    const size_t cell = all.pending()[j];
                    if (const auto mask = all.cellMask(planes, points[j], 0))
                        footprints[i].emplace_back(cell, mask);
                    // A covered center need not have any full subcube.
                    if (contains(planes, points[j]))
                    {
                        centers[i].push_back(cell);
                        ++center_count[cell];
                    }
                }
            }
            for (const auto &[cell, mask] : footprints[i])
            {
                for (const auto &other : owners[cell])
                    if (last_edge[other.index] != i && (mask & other.mask))
                    {
                        // A shared full subcube, not just touching faces.
                        edges[i].push_back(other.index);
                        edges[other.index].push_back(i);
                        last_edge[other.index] = i;
                    }
                owners[cell].push_back({i, mask});
            }
        }

        std::vector<size_t> order(n);
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return r.regions[a].planes.rows() > r.regions[b].planes.rows();
        });
        std::vector<uint8_t> live(n, 1);
        size_t survivors = n;
        for (size_t i : order)
        {
            if (std::any_of(centers[i].begin(), centers[i].end(),
                            [&](size_t cell) { return center_count[cell] == 1; }))
                continue;
            bool redundant = true;
            for (const auto &[cell, mask] : footprints[i])
            {
                uint64_t once = 0, twice = 0;
                for (const auto &o : owners[cell])
                    if (o.index != i && live[o.index])
                    {
                        twice |= once & o.mask;
                        once |= o.mask;
                    }
                if (mask & ~(options.shortcut_preserve_double ? twice : once))
                {
                    redundant = false;
                    break;
                }
            }
            if (!redundant)
                continue;
            if (!bypasses(i, edges, live))
            {
                ++r.shortcut_bridge_skips;
                continue;
            }
            live[i] = 0;
            --survivors;
            for (size_t cell : centers[i])
                --center_count[cell];
        }
        if (survivors == n)
            return;
        const auto before = storageBytes(r.regions);
        std::vector<Region> compact;
        compact.reserve(survivors);
        const size_t reused = r.reused_regions;
        r.planes = r.reused_regions = 0;
        for (size_t i = 0; i < n; ++i)
            if (live[i])
            {
                r.planes += r.regions[i].planes.rows();
                r.reused_regions += i < reused;
                compact.push_back(std::move(r.regions[i]));
            }
        r.regions.swap(compact);
        r.map_bytes = storageBytes(r.regions);
        r.shortcut_removed += n - survivors;
        r.shortcut_bytes_freed += before - r.map_bytes;
    }
}
