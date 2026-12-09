#include <convex_free_space/detail/region_inflation.hpp>
#include <firi/firi.hpp>
#include <convex_free_space/detail/timing.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
namespace convex_free_space::detail
{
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
                     Result &timing)
        {
            std::vector<int> active(halfspaces.rows(), 1), witnesses(obstacles.cols(), 0);
            auto excludes = [&](int face, int voxel)
            {
                return halfspaces.row(face).head<3>().dot(obstacles.col(voxel)) +
                           halfspaces(face, 3) -
                           half_voxel * halfspaces.row(face).head<3>().lpNorm<1>() >=
                       -tol;
            };
            auto witness_start = Clock::now();
            for (int j = 0; j < obstacles.cols(); ++j)
            {
                for (int i = 0; i < halfspaces.rows(); ++i)
                {
                    witnesses[j] += excludes(i, j);
                }
            }
            timing.prune_witness_seconds += elapsed(witness_start);
            int count = halfspaces.rows();
            for (int row = halfspaces.rows() - 1; row >= 0 && count > 4; --row)
            {
                witness_start = Clock::now();
                bool required = false;
                for (int j = 0; j < obstacles.cols(); ++j)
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
                timing.prune_lp_seconds += elapsed(lp_start);
                ++timing.prune_lp_calls;
                if (std::isfinite(value) && -value + halfspaces(row, 3) <= 1e-10)
                {
                    active[row] = 0;
                    --count;
                    witness_start = Clock::now();
                    for (int j = 0; j < obstacles.cols(); ++j)
                    {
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
                         int iterations, bool prune_planes, size_t &removed, Result &timing)
    {
        const Planes bounds = box(grid.lower, grid.upper());
        Planes raw;
        if (obstacles.cols() == 0)
        {
            return {bounds, seed};
        }
        auto stage_start = std::chrono::steady_clock::now();
        firi::Profile profile;
        ++timing.firi_calls;
        const bool ok = firi::firi(bounds, obstacles, seed, seed, raw, iterations, 1e-6, &profile);
        timing.firi_transform_seconds += profile.transform_seconds;
        timing.firi_halfspace_seconds += profile.halfspace_seconds;
        timing.firi_mvie_seconds += profile.mvie_seconds;
        timing.mvie_lp_seconds += profile.mvie_lp_seconds;
        timing.mvie_lbfgs_seconds += profile.mvie_lbfgs_seconds;
        timing.mvie_calls += profile.mvie_calls;
        timing.firi_seconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - stage_start).count();
        Planes halfspaces;
        {
            ScopedTimer repair_timer(timing.safety_repair_seconds);
            if (!ok || !raw.allFinite())
            {
                return {Planes(0, 4), seed};
            }
            std::vector<Eigen::Vector4d> planes;
            for (int i = 0; i < bounds.rows(); ++i)
            {
                planes.push_back(bounds.row(i));
            }
            for (int i = 0; i < raw.rows(); ++i)
            {
                Eigen::Vector4d plane = raw.row(i);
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
                plane[3] += 0.5 * grid.resolution * plane.head<3>().lpNorm<1>();
                // Retain the seed. Any obstacle no longer excluded is repaired below.
                if (plane.head<3>().dot(seed) + plane[3] <= tol)
                {
                    planes.push_back(plane);
                }
            }
            for (int j = 0; j < obstacles.cols(); ++j)
            {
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
            Planes reduced = prune(halfspaces, obstacles, grid.resolution / 2, timing);
            removed = halfspaces.rows() - reduced.rows();
            halfspaces = std::move(reduced);
        }
        timing.plane_prune_seconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - stage_start).count();
        return {std::move(halfspaces), seed};
    }
} // namespace convex_free_space::detail
