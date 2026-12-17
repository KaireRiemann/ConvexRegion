#pragma once
#include <convex_free_space/cover.hpp>
#include <Eigen/Geometry>

namespace convex_free_space::detail
{
    // A finite optimum alone is not a proof of redundancy. Seek a nonnegative
    // combination of at most three remaining normals whose bound is as strong.
    // In 3D a basic feasible dual solution needs at most three coefficients.
    template<class Matrix, class Bounds>
    bool impliesPlane(const Matrix &a, const Bounds &b, const Vec3 &n, double upper)
    {
        for (int i = 0; i < a.rows(); ++i)
            if ((a.row(i).transpose()-n).squaredNorm() == 0 && b[i] <= upper)
                return true;
        for (int i = 0; i < a.rows()-2; ++i)
        {
            const Vec3 u = a.row(i);
            for (int j = i+1; j < a.rows()-1; ++j)
            {
                const Vec3 v = a.row(j);
                const Vec3 uv = u.cross(v);
                for (int k = j+1; k < a.rows(); ++k)
                {
                    const Vec3 w = a.row(k);
                    const double det = uv.dot(w);
                    if (std::abs(det) < 1e-10) continue;
                    Vec3 weights(n.dot(v.cross(w)), n.dot(w.cross(u)), n.dot(uv));
                    weights /= det;
                    if (weights.minCoeff() < -1e-12 || weights.maxCoeff() > 1e4) continue;
                    weights = weights.cwiseMax(0.);
                    const Vec3 diff = weights.x()*u + weights.y()*v + weights.z()*w - n;
                    if (diff.lpNorm<1>() > 1e-12) continue;
                    if (weights.x()*b[i]+weights.y()*b[j]+weights.z()*b[k] <= upper+1e-10)
                        return true;
                }
            }
        }
        return false;
    }

    inline bool withinWindow(const Grid &grid, const Planes &h)
    {
        for (int k=0; k<3; ++k)
        {
            const Vec3 axis = Vec3::Unit(k);
            if (!impliesPlane(h.leftCols<3>(), -h.col(3), axis, grid.upper()[k]) ||
                !impliesPlane(h.leftCols<3>(), -h.col(3), -axis, -grid.lower[k]))
                return false;
        }
        return true;
    }

    // Solve in a seed-local frame and check every triple intersection against
    // all of the original planes. Never emit an extrapolated dual-hull vertex.
    inline bool windowVertices(const Grid &grid, const Region &region, Eigen::Matrix3Xd &vertices)
    {
        const auto &h = region.planes;
        const auto &origin = region.seed;
        const Eigen::VectorXd d = -h.col(3) - h.leftCols<3>() * origin;
        std::vector<Vec3> points;
        for (int i=0; i<h.rows()-2; ++i)
        {
            const Vec3 u = h.row(i).head<3>();
            for (int j=i+1; j<h.rows()-1; ++j)
            {
                const Vec3 v = h.row(j).head<3>();
                const Vec3 uv = u.cross(v);
                for (int k=j+1; k<h.rows(); ++k)
                {
                    const Vec3 w = h.row(k).head<3>();
                    const double det = uv.dot(w);
                    if (std::abs(det) < 1e-10) continue;
                    const Vec3 x = origin + (d[i]*v.cross(w)+d[j]*w.cross(u)+d[k]*uv)/det;
                    if (!x.allFinite() || (x-grid.upper()).maxCoeff() > 1e-8 ||
                        (grid.lower-x).maxCoeff() > 1e-8 || !contains(h,x)) continue;
                    bool duplicate = false;
                    for (const auto &prev : points)
                        if ((x-prev).squaredNorm()<1e-16) { duplicate = true; break; }
                    if (!duplicate) points.push_back(x);
                }
            }
        }
        vertices.resize(3,points.size());
        for (size_t i=0; i<points.size(); ++i) vertices.col(i) = points[i];
        return points.size() >= 4;
    }
}
