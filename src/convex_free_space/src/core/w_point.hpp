#pragma once
#include <convex_free_space/cover.hpp>
#include "../../third_party/smooth_union/Inflation.hpp"

namespace convex_free_space::detail
{
    // One map per immutable snapshot. Candidate packets borrow its storage.
    class WPoint
    {
        cfs_w::Options options_;
        cfs_w::ObstacleMap map_;
        cfs_w::detail::Workspace scratch_;
        cfs_w::detail::Candidates candidates_;
        cfs_w::detail::Draft box_;

        static cfs_w::ObstacleMap makeMap(const Grid &grid, const Eigen::Matrix3Xd &obstacles)
        {
            std::vector<Vec3> centers;
            centers.reserve(obstacles.cols());
            for (int i = 0; i < obstacles.cols(); ++i)
                centers.push_back(obstacles.col(i));
            return cfs_w::ObstacleMap::fromOccupiedVoxels(centers, grid.resolution);
        }

    public:
        WPoint(const Grid &grid, const Eigen::Matrix3Xd &obstacles) : map_(makeMap(grid, obstacles))
        {
            // The binary grid already marks inflated and unknown cubes as blocked.
            options_.robot_radius = options_.safety_margin = options_.certificate_margin = 0;
            box_.lower = grid.lower;
            box_.upper = grid.upper();
            cfs_w::detail::Deadline deadline(options_.budget_ms);
            candidates_ = cfs_w::detail::candidates({map_, options_, deadline, 0}, box_);
        }
        WPoint(const WPoint &) = delete;
        WPoint &operator=(const WPoint &) = delete;

        Planes cut(const Vec3 &seed)
        {
            auto cell = box_;
            cell.first = cell.last = seed;
            cfs_w::detail::Deadline deadline(options_.budget_ms);
            try
            {
                cfs_w::detail::inflate({map_, options_, deadline, 0}, candidates_, cell, scratch_);
            }
            catch (const cfs_w::detail::Failure &failure)
            {
                if (failure.status == cfs_w::Status::InsufficientClearance ||
                    failure.status == cfs_w::Status::Capacity)
                    return Planes(0, 4);
                throw std::runtime_error(failure.message);
            }
            Planes rows(cell.faceCount(), 4);
            for (int i = 0; i < rows.rows(); ++i)
            {
                rows.row(i).head<3>() = cell.face(i).normal.transpose();
                rows(i, 3) = -cell.face(i).bound;
            }
            return rows;
        }
    };
}
