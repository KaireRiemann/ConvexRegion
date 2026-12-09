#include <convex_free_space/cover.hpp>
#include <cmath>
#include <stdexcept>
namespace convex_free_space
{
    namespace
    {
        constexpr double tol = 1e-8;
    }
    Vec3 Grid::center(size_t i) const
    {
        const int z = i % size.z();
        i /= size.z();
        const int y = i % size.y();
        const int x = i / size.y();
        return lower + resolution * (Vec3(x, y, z) + Vec3::Constant(0.5));
    }
    void Grid::validate() const
    {
        if (!lower.allFinite() || !std::isfinite(resolution) || resolution <= 0 ||
            (size.array() <= 0).any() ||
            size_t(size.x()) * size_t(size.y()) * size_t(size.z()) != free.size())
        {
            throw std::invalid_argument("Invalid grid geometry/storage");
        }
    }
    bool contains(const Planes &h, const Vec3 &p, double half)
    {
        if (!h.rows())
        {
            return false;
        }
        for (int j = 0; j < h.rows(); ++j)
        {
            if (h.row(j).head<3>().dot(p) + h(j, 3) + half * h.row(j).head<3>().lpNorm<1>() > tol)
            {
                return false;
            }
        }
        return true;
    }
    bool separatesVoxel(const Planes &h, const Vec3 &p, double half)
    {
        for (int j = 0; j < h.rows(); ++j)
        {
            if (h.row(j).head<3>().dot(p) + h(j, 3) - half * h.row(j).head<3>().lpNorm<1>() >= -tol)
            {
                return true;
            }
        }
        return false;
    }
    size_t storageBytes(const std::vector<Region> &regions)
    {
        size_t bytes = sizeof(regions) + regions.capacity() * sizeof(Region);
        for (const auto &r : regions)
        {
            bytes += r.planes.size() * sizeof(double);
        }
        return bytes; // owned C++ payload/capacity, excluding allocator metadata
    }

} // namespace convex_free_space
