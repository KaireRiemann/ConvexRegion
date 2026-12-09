#include <ros/ros.h>
#include <convex_free_space/StaticGrid.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_srvs/Trigger.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <random>
#include <map_utils/struct_map_gen.hpp>
#include <chrono>
#include <fstream>
#include <numeric>

class Environment
{
    ros::NodeHandle nh_{"~"};
    ros::Publisher grid_pub_, cloud_pub_;
    ros::ServiceServer regenerate_;
    uint32_t revision_{0};

public:
    Environment()
    {
        grid_pub_ = nh_.advertise<convex_free_space::StaticGrid>("grid", 1, true);
        cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("cloud", 1, true);
        regenerate_ = nh_.advertiseService("regenerate", &Environment::regenerate, this);
    }
    bool regenerate(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &out)
    {
        try
        {
            generate();
            out.success = true;
            out.message = "Published atomic complete environment snapshot";
        }
        catch (const std::exception &e)
        {
            out.success = false;
            out.message = e.what();
        }
        return true;
    }
    void generate()
    {
        const auto start = std::chrono::steady_clock::now();
        param_env::GridMapParams gp{};
        std::vector<double> size, origin;
        nh_.param("map/size", size, std::vector<double>{20, 20, 5});
        nh_.param("map/origin", origin, std::vector<double>{-10, -10, 0});
        if (size.size() != 3 || origin.size() != 3)
        {
            throw std::invalid_argument("Map size/origin require 3 numbers");
        }
        nh_.param("map/resolution", gp.resolution_, 0.2);
        if (!std::isfinite(gp.resolution_) || gp.resolution_ <= 0)
        {
            throw std::invalid_argument("Invalid resolution");
        }
        size_t count = 1;
        for (int k = 0; k < 3; ++k)
        {
            const double cells = size[k] / gp.resolution_;
            if (!std::isfinite(cells) || !std::isfinite(origin[k]) || cells < 1 ||
                std::abs(cells - std::round(cells)) > 1e-6)
            {
                throw std::invalid_argument(
                    "Map extents must be positive integer multiples of resolution");
            }
            gp.basic_mp_.map_size_[k] = size[k];
            gp.basic_mp_.map_origin_[k] = origin[k];
            count *= std::lround(cells);
        }
        if (count > 20000000)
        {
            throw std::invalid_argument("Demo map limit is 20 million cells");
        }
        param_env::MapGenParams params{};
        nh_.param("params/cylinder_ratio", params.cylinder_ratio_, 0.04);
        nh_.param("params/circle_ratio", params.circle_ratio_, 0.0);
        nh_.param("params/gate_ratio", params.gate_ratio_, 0.0);
        nh_.param("params/ellip_ratio", params.ellip_ratio_, 0.0);
        nh_.param("params/poly_ratio", params.poly_ratio_, 0.0);
        nh_.param("params/w1", params.w1_, 0.3);
        nh_.param("params/w2", params.w2_, 0.8);
        nh_.param("params/w3", params.w3_, 1.5);
        nh_.param("params/add_noise", params.add_noise_, false);
        double total = 0;
        for (double ratio : {params.cylinder_ratio_, params.circle_ratio_, params.gate_ratio_,
                             params.ellip_ratio_, params.poly_ratio_})
        {
            if (!std::isfinite(ratio) || ratio < 0)
            {
                throw std::invalid_argument("Ratios must be finite and nonnegative");
            }
            total += ratio;
        }
        if (total > 0.3)
        {
            throw std::invalid_argument("Demo generator supports total requested occupancy <= 0.3");
        }
        if (!std::isfinite(params.w1_) || !std::isfinite(params.w2_) ||
            !std::isfinite(params.w3_) || params.w1_ < gp.resolution_ || params.w2_ < params.w1_ ||
            params.w3_ < params.w1_)
        {
            throw std::invalid_argument("Require resolution <= w1 <= w2 and w1 <= w3");
        }
        int seed = 1;
        nh_.param("map_seed", seed, 1);
        if (seed < 0)
        {
            throw std::invalid_argument("map_seed must be nonnegative");
        }
        double clearance = 0;
        nh_.param("clearance", clearance, 0.0);
        if (!std::isfinite(clearance) || clearance < 0 ||
            clearance > *std::min_element(size.begin(), size.end()) / 2)
        {
            throw std::invalid_argument("Invalid clearance");
        }
        std::string scene, frame, output;
        nh_.param<std::string>("scene", scene, "forest");
        nh_.param<std::string>("frame_id", frame, "world");
        nh_.param<std::string>("output_prefix", output, "");
        // Keep geometry generation and FIRI in separate executables: their upstream
        // geo_utils headers define different versions of the same namespace.
        param_env::polyRandomEngine().seed(seed);
        std::srand(seed);
        param_env::StructMapGenerator generator;
        generator.vel_h.setZero();
        generator.initParams(gp);
        double map_seed = seed;
        generator.randomUniMapGen(params, map_seed, false);
        param_env::GridMap native;
        generator.getGridMap(native);
        native.getMapParams(gp);
        convex_free_space::StaticGrid snapshot;
        snapshot.header.frame_id = frame;
        snapshot.header.seq = ++revision_;
        snapshot.header.stamp = ros::Time::now();
        snapshot.origin.x = origin[0];
        snapshot.origin.y = origin[1];
        snapshot.origin.z = origin[2];
        snapshot.resolution = gp.resolution_;
        snapshot.map_seed = seed;
        snapshot.scene = scene;
        snapshot.clearance = clearance;
        for (int k = 0; k < 3; ++k)
        {
            snapshot.size[k] = gp.map_grid_size_[k];
        }
        snapshot.occupied.assign(count, 0);
        auto index = [&](int x, int y, int z)
        {
            return (size_t(x) * snapshot.size[1] + y) * snapshot.size[2] + z;
        };
        // Native occupancy is ground truth: no occupancy inference from sparse cloud.
        std::vector<Eigen::Vector3i> occupied;
        for (int x = 0; x < gp.map_grid_size_.x(); ++x)
        {
            for (int y = 0; y < gp.map_grid_size_.y(); ++y)
            {
                for (int z = 0; z < gp.map_grid_size_.z(); ++z)
                {
                    if (native.isOcc(Eigen::Vector3i(x, y, z)) == 1)
                    {
                        occupied.emplace_back(x, y, z);
                    }
                }
            }
        }
        const int steps = std::ceil(clearance / gp.resolution_ - 1e-10);
        for (const auto &c : occupied)
        {
            for (int x = std::max(0, c.x() - steps);
                 x <= std::min(gp.map_grid_size_.x() - 1, c.x() + steps); ++x)
            {
                for (int y = std::max(0, c.y() - steps);
                     y <= std::min(gp.map_grid_size_.y() - 1, c.y() + steps); ++y)
                {
                    for (int z = std::max(0, c.z() - steps);
                         z <= std::min(gp.map_grid_size_.z() - 1, c.z() + steps); ++z)
                    {
                        snapshot.occupied[index(x, y, z)] = 1;
                    }
                }
            }
        }
        bool ground = false;
        nh_.param("ground_plane", ground, false);
        if (ground)
        {
            for (int x = 0; x < gp.map_grid_size_.x(); ++x)
            {
                for (int y = 0; y < gp.map_grid_size_.y(); ++y)
                {
                    snapshot.occupied[index(x, y, 0)] = 1;
                }
            }
        }
        pcl::PointCloud<pcl::PointXYZ> cloud;
        for (int x = 0; x < gp.map_grid_size_.x(); ++x)
        {
            for (int y = 0; y < gp.map_grid_size_.y(); ++y)
            {
                for (int z = 0; z < gp.map_grid_size_.z(); ++z)
                {
                    if (snapshot.occupied[index(x, y, z)])
                    {
                        cloud.push_back(pcl::PointXYZ(origin[0] + (x + .5) * gp.resolution_,
                                                      origin[1] + (y + .5) * gp.resolution_,
                                                      origin[2] + (z + .5) * gp.resolution_));
                    }
                }
            }
        }
        snapshot.generation_seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (!output.empty())
        {
            if (!cloud.empty() &&
                pcl::io::savePCDFileBinary(output + "_environment.pcd", cloud) < 0)
            {
                throw std::runtime_error("Could not save environment PCD");
            }
            std::ofstream mask(output + "_occupancy.bin", std::ios::binary);
            mask.write(reinterpret_cast<const char *>(snapshot.occupied.data()),
                       snapshot.occupied.size());
            if (!mask)
            {
                throw std::runtime_error("Could not save occupancy mask");
            }
        }
        sensor_msgs::PointCloud2 msg;
        pcl::toROSMsg(cloud, msg);
        msg.header = snapshot.header;
        grid_pub_.publish(snapshot);
        cloud_pub_.publish(msg);
        ROS_INFO("KR_MAP scene=%s seed=%d size=%u,%u,%u occupied=%zu generated=%.3fs",
                 scene.c_str(), seed, snapshot.size[0], snapshot.size[1], snapshot.size[2],
                 cloud.size(), snapshot.generation_seconds);
    }
};
int main(int argc, char **argv)
{
    ros::init(argc, argv, "environment");
    try
    {
        Environment map;
        map.generate();
        bool once = false;
        ros::NodeHandle("~").param("exit_after_generate", once, false);
        if (!once)
        {
            ros::spin();
        }
        return 0;
    }
    catch (const std::exception &e)
    {
        ROS_FATAL_STREAM(e.what());
        return 1;
    }
}
