#include <convex_free_space/detail/window.hpp>
#include <convex_free_space/detail/region_inflation.hpp>
#include <firi/firi.hpp>
#include <convex_free_space/detail/halfspace_geometry.hpp>
#include <convex_free_space/detail/timing.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
namespace convex_free_space::detail
{
    Columns blockerColumns(const Eigen::Matrix3Xd &obstacles)
    {
        Columns columns;
        for (int i = 0; i < obstacles.cols(); ++i)
        {
            if (!i || obstacles(0,i) != obstacles(0,i-1) ||
                obstacles(1,i) != obstacles(1,i-1) || obstacles(2,i) < obstacles(2,i-1))
                columns.push_back({i, i+1});
            else
                columns.back().end = i+1;
        }
        return columns;
    }

    namespace
    {
        constexpr double tol = 1e-8;
        Planes box(const Vec3 &lower, const Vec3 &upper)
        {
            Planes halfspaces = Planes::Zero(6, 4);
            for (int k = 0; k < 3; ++k)
            {
                halfspaces(2 * k, k) = 1;
                halfspaces(2 * k, 3) = -upper[k];
                halfspaces(2 * k + 1, k) = -1;
                halfspaces(2 * k + 1, 3) = lower[k];
            }
            return halfspaces;
        }
        // Remove LP-redundant inequalities only if every blocked voxel keeps an
        // explicit separating-face witness. This preserves the final safety audit.
        Planes prune(const Planes &halfspaces, const Eigen::Matrix3Xd &obstacles, double half_voxel,
                     Result &timing, const Columns *columns)
        {
            const auto rows = halfspaces.rows();
            std::vector<int> active(rows, 1);
            // Most candidates have < 64 faces. Cache exact separating witnesses once.
            // For larger candidates use the original counts, with no limit on face count.
            const bool packed = !columns && rows <= 64;
            std::vector<uint64_t> masks(packed ? obstacles.cols() : 0, 0);
            std::vector<int> witnesses(packed || columns ? 0 : obstacles.cols(), 0);
            auto witness_start = Clock::now();
            const Eigen::VectorXd support =
                half_voxel * halfspaces.leftCols<3>().cwiseAbs().rowwise().sum();
            auto excludes = [&](int face, int voxel)
            {
                return halfspaces.row(face).head<3>().dot(obstacles.col(voxel)) +
                           halfspaces(face, 3) - support[face] >= -tol;
            };
            // Each blocked cube needs just one live separator. A column
            // may be certified by testing the endpoint minimizing n dot p.
            // Reassign its witness only when that face is considered for removal.
            std::vector<std::vector<Column>> assigned(columns ? rows : 0);
            auto assign = [&](Column span, int skip) {
                for (int i = 0; i < rows; ++i)
                {
                    if (!active[i] || i == skip) continue;
                    const int endpoint = halfspaces(i,2) < 0 ? span.end - 1 : span.begin;
                    if (excludes(i, endpoint))
                    {
                        assigned[i].push_back(span);
                        if (span.end - span.begin > 1) ++timing.witness_column_hits;
                        return true;
                    }
                }
                return false;
            };
            auto assignSplit = [&](Column span, int skip) {
                if (assign(span, skip)) return true;
                if (span.end - span.begin == 1) return false;
                ++timing.witness_splits;
                for (int j = span.begin; j < span.end; ++j)
                    if (!assign({j, j+1}, skip)) return false;
                return true;
            };
            uint64_t required_faces = 0;
            if (columns)
            {
                for (const auto span : *columns)
                    if (!assignSplit(span, -1))
                        return halfspaces; // fail closed: retain faces for the final audit
            }
            else if (packed)
            {
                for (int i = 0; i < rows; ++i)
                    for (int j = 0; j < obstacles.cols(); ++j)
                        masks[j] |= uint64_t(excludes(i, j)) << i;
                for (auto m : masks)
                    if ((m & (m - 1)) == 0) required_faces |= m;
            }
            else
            {
                for (int j = 0; j < obstacles.cols(); ++j)
                    for (int i = 0; i < rows; ++i)
                        witnesses[j] += excludes(i, j);
            }
            timing.prune_witness_seconds += elapsed(witness_start);
            int count = halfspaces.rows();
            for (int row = halfspaces.rows() - 1; row >= 0 && count > 4; --row)
            {
                witness_start = Clock::now();
                bool required = packed && (required_faces & (uint64_t(1) << row));
                if (columns)
                {
                    // If replacement fails, keep this face. Previously reassigned
                    // spans still have valid live witnesses, even if the LP keeps it.
                    for (const auto span : assigned[row])
                        if (!assignSplit(span, row))
                        {
                            required = true;
                            break;
                        }
                }
                for (int j = 0; !columns && !packed && j < obstacles.cols(); ++j)
                {
                    if (witnesses[j] == 1 && excludes(row, j))
                    {
                        required = true;
                        break;
                    }
                }
                timing.prune_witness_seconds += elapsed(witness_start);
                if (required)
                {
                    continue;
                }
                const auto lp_start = Clock::now();
                Eigen::MatrixX3d a(count - 1, 3);
                Eigen::VectorXd b(count - 1);
                int index = 0;
                for (int i = 0; i < halfspaces.rows(); ++i)
                {
                    if (active[i] && i != row)
                    {
                        a.row(index) = halfspaces.row(i).head<3>();
                        b[index++] = -halfspaces(i, 3);
                    }
                }
                const Vec3 objective = -halfspaces.row(row).head<3>().transpose();
                Vec3 optimum;
                const double value = sdlp::linprog<3>(objective, a, b, optimum);
                ++timing.prune_lp_calls;
                const bool proposed = std::isfinite(value) && -value + halfspaces(row, 3) <= 1e-10;
                const bool proven = proposed && impliesPlane(a, b, -objective, -halfspaces(row, 3));
                timing.prune_lp_seconds += elapsed(lp_start);
                timing.prune_unproven += proposed && !proven;
                if (proven)
                {
                    active[row] = 0;
                    --count;
                    if (columns) continue;
                    witness_start = Clock::now();
                    if (packed)
                    {
                        const uint64_t keep = ~(uint64_t(1) << row);
                        for (auto &m : masks)
                        {
                            m &= keep;
                            // Deletion can only add new unique witnesses.
                            if ((m & (m - 1)) == 0) required_faces |= m;
                        }
                    }
                    else
                    {
                        for (int j = 0; j < obstacles.cols(); ++j)
                            witnesses[j] -= excludes(row, j);
                    }
                    timing.prune_witness_seconds += elapsed(witness_start);
                }
            }
            Planes out(count, 4);
            int index = 0;
            for (int i = 0; i < halfspaces.rows(); ++i)
            {
                if (active[i])
                {
                    out.row(index++) = halfspaces.row(i);
                }
            }
            return out;
        }

    } // namespace
    // Support-function certificate: one plane separates the ENTIRE blocked cube.
    // Merely rejecting blocked voxel centers would not establish collision freedom.
    Region inflateRegion(const Grid &grid, const Eigen::Matrix3Xd &obstacles, const Vec3 &seed,
                         int iterations, bool prune_planes, size_t &removed, Result &timing,
                         Planes *first_round, const Columns *columns, const Planes *voxel_planes)
    {
        const Planes bounds = box(grid.lower, grid.upper());
        Planes raw;
        if (obstacles.cols() == 0)
        {
            return {bounds, seed};
        }
        auto stage_start = std::chrono::steady_clock::now();
        if (voxel_planes)
        {
            if (!voxel_planes->rows() || !voxel_planes->allFinite())
                return {Planes(0, 4), seed};
        }
        else
        {
            firi::Profile profile;
            ++timing.firi_calls;
            const bool resume = first_round && iterations > 1 && first_round->rows();
            if (resume)
                raw.swap(*first_round);
            bool fast=false;
            if (!resume && columns)
            {
                const auto start=Clock::now();
                fast=columnFirstRound(bounds,obstacles,*columns,seed,grid.resolution,raw);
                const double seconds=elapsed(start);
                timing.column_round_seconds+=seconds;
                profile.halfspace_seconds+=seconds;
                if (fast) ++timing.column_rounds;
                else ++timing.column_fallbacks;
            }
            const bool ok = (fast && iterations==1) ||
                firi::firi(bounds, obstacles, seed, seed, raw, iterations, 1e-6, &profile, resume || fast);
            if (first_round && iterations == 1 && ok && raw.allFinite())
                *first_round = raw;
            timing.firi_transform_seconds += profile.transform_seconds;
            timing.firi_halfspace_seconds += profile.halfspace_seconds;
            timing.firi_mvie_seconds += profile.mvie_seconds;
            timing.mvie_lp_seconds += profile.mvie_lp_seconds;
            timing.mvie_lbfgs_seconds += profile.mvie_lbfgs_seconds;
            timing.mvie_calls += profile.mvie_calls;
            timing.firi_seconds +=
                std::chrono::duration<double>(std::chrono::steady_clock::now() - stage_start).count();
            if (!ok || !raw.allFinite())
                return {Planes(0, 4), seed};
        }
        const Planes &input = voxel_planes ? *voxel_planes : raw;
        Planes halfspaces;
        {
            ScopedTimer repair_timer(timing.safety_repair_seconds);
            std::vector<Eigen::Vector4d> planes;
            for (int i = 0; i < bounds.rows(); ++i)
            {
                planes.push_back(bounds.row(i));
            }
            for (int i = 0; i < input.rows(); ++i)
            {
                Eigen::Vector4d plane = input.row(i);
                const double norm = plane.head<3>().norm();
                if (norm < 1e-12)
                {
                    continue;
                }
                plane /= norm;
                // The domain boundary describes a face, not an obstacle voxel center.
                // Eroding it would permanently discard the outer free voxel layer.
                bool is_bound = false;
                for (int k = 0; k < bounds.rows(); ++k)
                {
                    if ((plane - bounds.row(k).transpose()).norm() < 1e-7)
                    {
                        is_bound = true;
                        break;
                    }
                }
                if (is_bound)
                {
                    continue;
                }
                if (!voxel_planes)
                    plane[3] += 0.5 * grid.resolution * plane.head<3>().lpNorm<1>();
                // Retain the seed. Any obstacle no longer excluded is repaired below.
                if (plane.head<3>().dot(seed) + plane[3] <= tol)
                {
                    planes.push_back(plane);
                }
            }
            size_t column = 0;
            std::vector<double> support;
            if (columns)
                for (const auto &plane : planes)
                    support.push_back(.5 * grid.resolution * plane.head<3>().lpNorm<1>());
            for (int j = 0; j < obstacles.cols(); ++j)
            {
                if (columns && column < columns->size() && j == (*columns)[column].begin)
                {
                    const auto span = (*columns)[column++];
                    bool whole = false;
                    if (span.end - j > 1)
                    {
                        for (size_t k = 0; k < planes.size(); ++k)
                        {
                            const auto &plane = planes[k];
                            const int endpoint = plane[2] < 0 ? span.end - 1 : j;
                            if (plane.head<3>().dot(obstacles.col(endpoint)) + plane[3] -
                                support[k] >= -tol)
                            {
                                whole = true;
                                break;
                            }
                        }
                    }
                    if (whole)
                    {
                        ++timing.repair_column_hits;
                        timing.repair_voxels_skipped += span.end - j;
                        j = span.end - 1;
                        continue;
                    }
                }
                const Vec3 center = obstacles.col(j);
                bool separated = false;
                for (const auto &plane : planes)
                {
                    if (plane.head<3>().dot(center) + plane[3] -
                            0.5 * grid.resolution * plane.head<3>().lpNorm<1>() >=
                        -tol)
                    {
                        separated = true;
                        break;
                    }
                }
                if (separated)
                {
                    continue;
                }
                const Vec3 near = seed.cwiseMax(center - Vec3::Constant(0.5 * grid.resolution))
                                      .cwiseMin(center + Vec3::Constant(0.5 * grid.resolution));
                Vec3 normal = near - seed;
                if (normal.norm() < 1e-10)
                {
                    return {Planes(0, 4), seed};
                }
                normal.normalize();
                Eigen::Vector4d plane;
                plane.head<3>() = normal;
                plane[3] = -normal.dot(near);
                if (columns)
                    support.push_back(.5 * grid.resolution * plane.head<3>().lpNorm<1>());
                planes.push_back(plane);
            }
            // Merge parallel constraints, retaining the strongest halfspace.
            std::vector<Eigen::Vector4d> compact;
            for (const auto &plane : planes)
            {
                bool merged = false;
                for (auto &keep : compact)
                {
                    if ((plane.head<3>() - keep.head<3>()).norm() < 1e-12)
                    {
                        keep[3] = std::max(keep[3], plane[3]);
                        merged = true;
                        break;
                    }
                }
                if (!merged)
                {
                    compact.push_back(plane);
                }
            }
            halfspaces.resize(compact.size(), 4);
            for (size_t i = 0; i < compact.size(); ++i)
            {
                halfspaces.row(i) = compact[i];
            }
        }
        stage_start = std::chrono::steady_clock::now();
        if (prune_planes && obstacles.cols())
        {
            Planes reduced = prune(halfspaces, obstacles, grid.resolution / 2, timing, columns);
            removed = halfspaces.rows() - reduced.rows();
            halfspaces = std::move(reduced);
        }
        timing.plane_prune_seconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - stage_start).count();
        return {std::move(halfspaces), seed};
    }
} // namespace convex_free_space::detail
