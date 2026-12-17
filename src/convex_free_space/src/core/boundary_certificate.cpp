#include <convex_free_space/detail/boundary_certificate.hpp>
#include <convex_free_space/detail/timing.hpp>

namespace convex_free_space::detail
{
    BoundaryCertificate::BoundaryCertificate(const Grid &grid, int subdivisions)
        : grid_(grid), subdivisions_(subdivisions), scale_(subdivisions == 8 ? 64 : 8)
    {
        for (int k = 0; k < 8; ++k)
            offsets_[k] = Vec3(k & 4 ? 1 : -1, k & 2 ? 1 : -1, k & 1 ? 1 : -1)
                          * (grid.resolution / 4);
    }

    void BoundaryCertificate::initialize(const CoverageTracker &base)
    {
        cells_.clear();
        columns_.clear();
        cells_.reserve(base.pending().size());
        for (size_t i : base.pending())
        {
            const Vec3 center = grid_.center(i);
            if (cells_.empty() || center.x() != cells_.back().center.x() ||
                center.y() != cells_.back().center.y())
                columns_.emplace_back(cells_.size(), cells_.size());
            ++columns_.back().second;
            cells_.push_back({i, center});
        }
    }

    void BoundaryCertificate::add(const CoverageTracker &base, const Planes &p)
    {
        const double half = grid_.resolution / 2;
        const Eigen::VectorXd support = half * p.leftCols<3>().cwiseAbs().rowwise().sum();
        for (const auto &[begin, end] : columns_)
        {
            bool outside = false;
            for (int k = 0; k < p.rows(); ++k)
            {
                const auto &c = cells_[p(k, 2) < 0 ? end - 1 : begin].center;
                if (p.row(k).head<3>().dot(c) + p(k, 3) - support[k] > 1e-8)
                {
                    outside = true;
                    break;
                }
            }
            if (outside) continue;
            for (size_t i = begin; i < end; ++i)
            {
                auto &cell = cells_[i];
                unsigned missing = 255u & ~base.mask(cell.index);
                if (!missing || separatesVoxel(p, cell.center, half)) continue;
                while (missing)
                {
                    const int k = __builtin_ctz(missing);
                    missing &= missing - 1;
                    const Vec3 parent = cell.center + offsets_[k];
                    if (separatesVoxel(p, parent, half / 2)) continue;
                    auto &bits = cell.bits[k];
                    for (int j = 0; j < 8; ++j)
                    {
                        const uint64_t group = scale_ == 8 ? (uint64_t(1) << j)
                                                           : (uint64_t(255) << (8*j));
                        if ((bits & group) == group) continue;
                        const Vec3 child = parent + offsets_[j] / 2;
                        if (contains(p, child, half / 4))
                            bits |= group;
                        else if (scale_ == 64 && !separatesVoxel(p, child, half / 4))
                        {
                            for (int m = 0; m < 8; ++m)
                            {
                                const uint64_t bit = uint64_t(1) << (8*j + m);
                                if (!(bits & bit) && contains(p, child + offsets_[m] / 4, half / 8))
                                    bits |= bit;
                            }
                        }
                    }
                }
            }
        }
    }

    void BoundaryCertificate::update(const CoverageTracker &base, Result &r)
    {
        if (processed_ == r.regions.size() && removed_ == r.shortcut_removed) return;
        ScopedTimer timer(r.boundary_seconds);
        // Shortcut preserves the base union only. A removed region could be
        // the sole witness for a finer child. Rebuild even if counts coincide.
        if (removed_ != r.shortcut_removed)
        {
            processed_ = 0;
            removed_ = r.shortcut_removed;
        }
        if (!processed_) initialize(base);
        ++r.boundary_updates;
        for (; processed_ < r.regions.size(); ++processed_)
            add(base, r.regions[processed_].planes);
        extra_ = full_ = 0;
        for (const auto &cell : cells_)
        {
            unsigned missing = 255u & ~base.mask(cell.index);
            if (!missing) continue;
            size_t count = 0;
            const size_t possible = __builtin_popcount(missing) * scale_;
            while (missing)
            {
                count += __builtin_popcountll(cell.bits[__builtin_ctz(missing)]);
                missing &= missing - 1;
            }
            extra_ += count;
            full_ += count == possible;
        }
    }

    double BoundaryCertificate::lowerBound(const Result &r) const
    {
        return r.free_voxels ? double(r.covered_volume_units * scale_ + extra_) /
                               (double(r.free_voxels) * 8 * scale_) : 0;
    }

    void BoundaryCertificate::finalize(Result &r) const
    {
        r.covered_volume_units = r.covered_volume_units * scale_ + extra_;
        r.volume_units_per_voxel = 8 * scale_;
        r.covered_voxels += full_;
        r.boundary_extra_units = extra_;
    }
}
