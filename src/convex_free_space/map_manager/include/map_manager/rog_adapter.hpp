#pragma once
#include <convex_free_space/cover.hpp>
#include <rog_map/rog_map.h>
#include <ros/ros.h>
#include <cmath>
#include <stdexcept>
namespace convex_free_space::mapping
{
    class ROGAdapter : public rog_map::ROGMap
    {
        const double getSystemWalltimeNow() override
        {
            return ros::WallTime::now().toSec();
        }

    public:
        explicit ROGAdapter(const std::string &path)
        {
            cfg_ = rog_map::Config(path);
            init();
        }
        size_t probabilityBytes() const
        {
            return occupancy_buffer_.capacity() * sizeof(float);
        }
        // Numerical ground truth fixture: feed known hits/misses through ROG's usual
        // probabilistic commit and inflation. This is NOT simulated lidar/ray tracing.
        void loadFixture(const Grid &raw, const std::string &scene)
        {
            for (size_t i = 0; i < raw.free.size(); ++i)
            {
                const Vec3 p = raw.center(i);
                if (scene == "unknown" && p.x() > 3)
                {
                    continue;
                }
                rog_map::Vec3i id;
                probMapPosToGlobalIndex(p, id);
                if (!insideLocalMap(id))
                {
                    throw std::runtime_error("Fixture exceeds ROG local map");
                }
                for (int k = 0; k < 8; ++k)
                {
                    insertUpdateCandidate(id, !raw.free[i]);
                }
            }
            probabilisticMapFromCache();
        }
    };

    inline Grid fixture(double resolution, const std::string &scene)
    {
        if (scene != "empty" && scene != "pillars" && scene != "rooms" && scene != "unknown" &&
            scene != "blocked")
        {
            throw std::invalid_argument("scene must be empty, pillars, rooms, unknown or blocked");
        }
        Grid g;
        g.lower = Vec3(-6, -5, 0);
        g.resolution = resolution;
        g.size = Eigen::Vector3i(std::lround(12 / resolution), std::lround(10 / resolution),
                                 std::lround(4 / resolution));
        g.free.resize(size_t(g.size.x()) * g.size.y() * g.size.z(), 1);
        for (size_t i = 0; i < g.free.size(); ++i)
        {
            const Vec3 p = g.center(i);
            bool occ = scene == "blocked";
            if (scene == "pillars" || scene == "unknown")
            {
                for (double x : {-3., 0., 3.})
                {
                    for (double y : {-2., 2.})
                    {
                        occ |=
                            std::abs(p.x() - x) < 0.4 && std::abs(p.y() - y) < 0.4 && p.z() < 3.2;
                    }
                }
            }
            if (scene == "rooms")
            {
                occ |= std::abs(p.x()) < 0.2 && !(p.y() > -1.2 && p.y() < 1.2 && p.z() < 3);
                occ |= p.x() > 1 && p.x() < 4 && std::abs(p.y() - 1.6) < 0.2;
            }
            g.free[i] = !occ;
        }
        return g;
    }
} // namespace convex_free_space::mapping
