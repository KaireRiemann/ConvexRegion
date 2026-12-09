#pragma once
#include <convex_free_space/cover.hpp>
#include <convex_free_space/StaticGrid.h>
#ifdef CONVEX_ENABLE_ROG
#include <map_manager/rog_adapter.hpp>
#endif
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <visualization_msgs/MarkerArray.h>
#include <memory>

namespace convex_free_space
{
    // ROS orchestration only; extraction, metrics, and marker generation live in separate units.
    class CoverNode
    {
    public:
        CoverNode();
        bool run();
        int exitCode() const;
        bool demo() const;

    private:
        void readParameters();
        void advertiseTopics();
        void initializeRogInput(const std::string &config);
        void onStaticGrid(const StaticGrid::ConstPtr &message);
        bool trigger(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response);
        void clearPublished(bool retain_visuals = false);
        Grid snapshot();
        size_t rogBytes() const;
        std::string metrics(const Grid &grid, const Result &result);
        std::string serializeRegions(const Result &result, const std::string &summary);
        void publishTiming(const ros::WallTime &callback_start, double input_age_ms);
        void visualize(const Grid &grid, const Result &result);
        ros::NodeHandle nh_, pnh_{"~"};
#ifdef CONVEX_ENABLE_ROG
        std::unique_ptr<mapping::ROGAdapter> map_;
#endif
        Grid static_grid_;
        bool have_static_{false}, exit_after_{false};
        int exit_code_{0};
        uint32_t map_seed_{0};
        std::string grid_hash_;
        double generation_seconds_{0}, clearance_{0};
        ros::Subscriber static_sub_;
        ros::Publisher marker_pub_, metric_pub_, map_pub_, timing_pub_;
        uint32_t source_seq_{0};
        ros::Time source_stamp_;
        bool publish_diagnostics_{true}, log_progress_{true};
        std::string input_source_{"kr_param_map"};
        ros::Publisher occupancy_viz_pub_, regions_viz_pub_, edges_viz_pub_, seeds_viz_pub_,
            diagnostics_viz_pub_;
        ros::Subscriber cloud_sub_, odom_sub_;
        ros::ServiceServer service_;
        nav_msgs::Odometry odom_;
        bool have_odom_{false}, valid_cover_{false};
        std::string mode_, scene_, output_, frame_;
        Options options_;
        Result current_;
        std::vector<Region> reusable_regions_;
        bool reuse_regions_{false};
        double input_conversion_seconds_{0}, snapshot_copy_seconds_{0}, final_audit_seconds_{0};
        double serialization_seconds_{0}, visualization_seconds_{0}, publish_seconds_{0};
        double output_file_seconds_{0};
        Vec3 lower_{-6, -5, 0}, upper_{6, 5, 4};
    };
} // namespace convex_free_space
