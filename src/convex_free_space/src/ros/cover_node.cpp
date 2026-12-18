#include <convex_free_space/ros/cover_node.hpp>
#include <convex_free_space/detail/timing.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
namespace convex_free_space
{
    CoverNode::CoverNode()
    {
        readParameters();
        advertiseTopics();
        if (mode_ == "static")
        {
            static_sub_ = nh_.subscribe("environment_grid", 1, &CoverNode::onStaticGrid, this);
            return;
        }
        std::string config;
        pnh_.param<std::string>("map_config", config, "");
        initializeRogInput(config);
    }
    void CoverNode::readParameters()
    {
        pnh_.param("adaptive_coverage", options_.adaptive_coverage, false);
        pnh_.param("boundary_subdivisions", options_.boundary_subdivisions, 8);
        pnh_.param("refill_candidates", options_.refill_candidates, 1);
        pnh_.param("region_shortcut", options_.region_shortcut, false);
        pnh_.param("shortcut_preserve_double", options_.shortcut_preserve_double, false);
        pnh_.param("reuse_regions", reuse_regions_, false);
        pnh_.param("publish_diagnostics", publish_diagnostics_, true);
        pnh_.param("log_progress", log_progress_, true);
        pnh_.param<std::string>("input_source", input_source_, "kr_param_map");
        pnh_.param<std::string>("mode", mode_, "static");
        pnh_.param<std::string>("scene", scene_, "pillars");
        pnh_.param<std::string>("output_prefix", output_, "/tmp/convex_cover");
        pnh_.param<std::string>("frame_id", frame_, "world");
        pnh_.param("target_coverage", options_.target_coverage, 0.8);
        pnh_.param("max_memory_ratio", options_.max_memory_ratio, 0.5);
        pnh_.param("grid_bytes_per_voxel", options_.grid_bytes_per_voxel, 4.0);
        pnh_.param("max_regions", options_.max_regions, 500);
        pnh_.param("max_attempts", options_.max_attempts, 3000);
        pnh_.param("firi_iterations", options_.iterations, 3);
        int seed = 42;
        pnh_.param("random_seed", seed, 42);
        options_.random_seed = seed;
        pnh_.param<std::string>("seed_strategy", options_.seed_strategy, "uniform_uncovered");
        pnh_.param("overlap_penalty", options_.overlap_penalty, options_.overlap_penalty);
        pnh_.param("overlap_halo", options_.overlap_halo, options_.overlap_halo);
        pnh_.param("seed_candidates", options_.seed_candidates, 16);
        pnh_.param("coverage_subdivisions", options_.coverage_subdivisions, 2);
        pnh_.param("prune_redundant_planes", options_.prune_redundant_planes, true);
        pnh_.param("prefer_uncovered_centers", options_.prefer_uncovered_centers, true);
        int draws = 1000000;
        pnh_.param("max_seed_draws", draws, 1000000);
        if (draws < 1)
        {
            throw std::invalid_argument("max_seed_draws must be positive");
        }
        options_.max_seed_draws = draws;
        pnh_.param("exit_after_extract", exit_after_, false);
        std::vector<double> lo, hi;
        if (pnh_.getParam("roi_min", lo))
        {
            if (lo.size() != 3)
            {
                throw std::invalid_argument("roi_min needs 3 entries");
            }
            lower_ = Vec3(lo[0], lo[1], lo[2]);
        }
        if (pnh_.getParam("roi_max", hi))
        {
            if (hi.size() != 3)
            {
                throw std::invalid_argument("roi_max needs 3 entries");
            }
            upper_ = Vec3(hi[0], hi[1], hi[2]);
        }
        if (!lower_.allFinite() || !upper_.allFinite() || (upper_.array() <= lower_.array()).any())
        {
            throw std::invalid_argument("Invalid ROI bounds");
        }
    }
    void CoverNode::advertiseTopics()
    {
        timing_pub_ = pnh_.advertise<std_msgs::String>("timing", 100);
        marker_pub_ = pnh_.advertise<visualization_msgs::MarkerArray>("markers", 1, true);
        occupancy_viz_pub_ =
            pnh_.advertise<visualization_msgs::MarkerArray>("viz/occupancy", 1, true);
        regions_viz_pub_ = pnh_.advertise<visualization_msgs::MarkerArray>("viz/regions", 1, true);
        edges_viz_pub_ = pnh_.advertise<visualization_msgs::MarkerArray>("viz/edges", 1, true);
        seeds_viz_pub_ = pnh_.advertise<visualization_msgs::MarkerArray>("viz/seeds", 1, true);
        diagnostics_viz_pub_ =
            pnh_.advertise<visualization_msgs::MarkerArray>("viz/diagnostics", 1, true);
        metric_pub_ = pnh_.advertise<std_msgs::String>("metrics", 1, true);
        map_pub_ = pnh_.advertise<std_msgs::String>("map", 1, true);
        service_ = pnh_.advertiseService("extract", &CoverNode::trigger, this);
    }
    void CoverNode::onStaticGrid(const StaticGrid::ConstPtr &message)
    {
        const auto callback_start = ros::WallTime::now();
        const double input_age_ms = (ros::Time::now() - message->header.stamp).toSec() * 1000;
        try
        {
            // Only retain proposals in the same coordinate system and a forward stream.
            // All geometry is still re-certified against the current full snapshot.
            if (reuse_regions_ && input_source_ == "rog_map" && valid_cover_ &&
                current_.status == "target_reached" && frame_ == message->header.frame_id &&
                source_stamp_ < message->header.stamp && source_seq_ < message->header.seq &&
                static_grid_.resolution == message->resolution)
            {
                reusable_regions_ = std::move(current_.regions);
            }
            else
            {
                reusable_regions_.clear();
            }
            source_seq_ = message->header.seq;
            source_stamp_ = message->header.stamp;
            // Keep only the last completed visual snapshot while computing; map data is
            // invalidated.
            clearPublished(input_source_ == "rog_map");
            const auto input_start = detail::Clock::now();
            Grid next;
            next.lower = Vec3(message->origin.x, message->origin.y, message->origin.z);
            next.resolution = message->resolution;
            for (int k = 0; k < 3; ++k)
            {
                next.size[k] = message->size[k];
            }
            next.free.resize(message->occupied.size());
            uint64_t hash = 14695981039346656037ULL;
            for (size_t i = 0; i < next.free.size(); ++i)
            {
                if (message->occupied[i] > 1)
                {
                    throw std::invalid_argument("StaticGrid has non-binary occupancy");
                }
                next.free[i] = !message->occupied[i];
                hash ^= message->occupied[i];
                hash *= 1099511628211ULL;
            }
            next.validate();
            static_grid_ = std::move(next);
            have_static_ = true;
            map_seed_ = message->map_seed;
            scene_ = message->scene;
            frame_ = message->header.frame_id;
            generation_seconds_ = message->generation_seconds;
            clearance_ = message->clearance;
            std::ostringstream hex;
            hex << std::hex << hash;
            grid_hash_ = hex.str();
            input_conversion_seconds_ = detail::elapsed(input_start);
            exit_code_ = run() ? 0 : 2;
            publishTiming(callback_start, input_age_ms);
        }
        catch (const std::exception &e)
        {
            reusable_regions_.clear();
            ROS_ERROR_STREAM(e.what());
            exit_code_ = 1;
        }
        if (exit_after_)
        {
            ros::shutdown();
        }
    }
    void CoverNode::initializeRogInput(const std::string &config)
    {
#ifdef CONVEX_ENABLE_ROG
        map_ = std::make_unique<mapping::ROGAdapter>(config);
        if (mode_ == "demo")
        {
            map_->loadFixture(mapping::fixture(map_->getResolution(), scene_), scene_);
        }
        else if (mode_ == "live")
        {
            scene_ = "live";
            odom_sub_ =
                nh_.subscribe<nav_msgs::Odometry>("odom", 1,
                                                  [this](const nav_msgs::Odometry::ConstPtr &m)
                                                  {
                                                      odom_ = *m;
                                                      have_odom_ = true;
                                                  });
            cloud_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(
                "cloud", 1,
                [this](const sensor_msgs::PointCloud2::ConstPtr &m)
                {
                    if (!have_odom_ ||
                        std::abs((m->header.stamp - odom_.header.stamp).toSec()) > 0.2)
                    {
                        return;
                    }
                    if (m->header.frame_id != frame_ || odom_.header.frame_id != frame_)
                    {
                        ROS_WARN_THROTTLE(5,
                                          "Cloud/odom must already be in configured world frame");
                        return;
                    }
                    const auto &p = odom_.pose.pose.position;
                    const auto &q = odom_.pose.pose.orientation;
                    rog_map::PointCloud cloud;
                    pcl::fromROSMsg(*m, cloud);
                    clearPublished();
                    map_->updateMap(cloud,
                                    {Vec3(p.x, p.y, p.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z)});
                });
        }
        else
        {
            throw std::invalid_argument("mode must be static, demo or live");
        }
#else
        throw std::invalid_argument("Use static mode; build convex_cover_rog_node for ROG modes");
#endif
    }

    void CoverNode::clearPublished(bool retain_visuals)
    {
        if (!valid_cover_)
        {
            return;
        }
        visualization_msgs::MarkerArray a;
        visualization_msgs::Marker m;
        m.action = m.DELETEALL;
        a.markers.push_back(m);
        if (!retain_visuals)
        {
            marker_pub_.publish(a);
            for (auto *publisher : {&occupancy_viz_pub_, &regions_viz_pub_, &edges_viz_pub_,
                                    &seeds_viz_pub_, &diagnostics_viz_pub_})
            {
                publisher->publish(a);
            }
        }
        std_msgs::String msg;
        msg.data = "{\"status\":\"invalidated_by_map_update\"}";
        map_pub_.publish(msg);
        metric_pub_.publish(msg);
        valid_cover_ = false;
        current_ = Result{};
    }
    Grid CoverNode::snapshot()
    {
        if (mode_ == "static")
        {
            if (!have_static_)
            {
                throw std::runtime_error("No static environment received yet");
            }
            return static_grid_;
        }
#ifdef CONVEX_ENABLE_ROG
        Grid g;
        g.resolution = map_->getInfResolution();
        rog_map::Vec3i lo, hi;
        map_->infMapPosToGlobalIndex(lower_ + Vec3::Constant(1e-7), lo);
        map_->infMapPosToGlobalIndex(upper_ - Vec3::Constant(1e-7), hi);
        Vec3 first;
        map_->infMapGlobalIndexToPos(lo, first);
        g.lower = first - Vec3::Constant(0.5 * g.resolution);
        g.size = hi - lo + Eigen::Vector3i::Ones();
        if ((g.size.array() <= 0).any())
        {
            throw std::runtime_error("Invalid ROI");
        }
        g.free.resize(size_t(g.size.x()) * g.size.y() * g.size.z());
        for (size_t i = 0; i < g.free.size(); ++i)
        {
            const Vec3 p = g.center(i);
            g.free[i] =
                map_->insideLocalMap(p) && map_->isKnownFree(p) && map_->isKnownFreeInflate(p);
        }
        return g;
#else
        throw std::runtime_error("ROG adapter is not compiled in this executable");
#endif
    }
    size_t CoverNode::rogBytes() const
    {
#ifdef CONVEX_ENABLE_ROG
        return map_ ? map_->probabilityBytes() : 0;
#else
        return 0;
#endif
    }
    bool CoverNode::trigger(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response)
    {
        try
        {
            response.success = run();
            response.message = "Read ~metrics and output JSON for target/budget status";
        }
        catch (const std::exception &e)
        {
            response.success = false;
            response.message = e.what();
            ROS_ERROR_STREAM(e.what());
        }
        return true;
    }
    bool CoverNode::run()
    {
        const auto copy_start = detail::Clock::now();
        const Grid g = snapshot();
        snapshot_copy_seconds_ = detail::elapsed(copy_start);
        std::ofstream trace;
        if (!output_.empty())
        {
            trace.open(output_ + "_seeds.csv");
            if (!trace)
            {
                throw std::runtime_error("Cannot open seed trace output");
            }
            trace << "attempt,voxel,x,y,z,decision,gain_subvoxels,regions,planes,geometry_bytes,"
                     "coverage,elapsed_seconds,boundary_phase,free_space_coverage_lower_bound\n";
        }
        Result r = (reuse_regions_ && input_source_ == "rog_map")
                       ? extractIncremental(g, options_, reusable_regions_)
                       : extract(
                             g, options_,
                             [this](const Result &p)
                             {
                                 if (log_progress_ &&
                                     (p.regions.size() == 1 || p.regions.size() % 10 == 0))
                                 {
                                     ROS_INFO("Regions=%zu free_space_coverage_lower=%.2f%%",
                                              p.regions.size(), 100 * p.freeSpaceCoverage());
                                 }
                             },
                             [&](const SeedEvent &e)
                             {
                                 if (trace.is_open())
                                 {
                                     trace << std::setprecision(17) << e.attempt << "," << e.voxel
                                           << "," << e.seed.x() << "," << e.seed.y() << ","
                                           << e.seed.z() << "," << e.decision << "," << e.gain
                                           << "," << e.regions << "," << e.planes << ","
                                           << e.geometry_bytes << "," << e.coverage << ","
                                           << e.elapsed_seconds << "," << e.boundary_phase << ","
                                           << e.coverage << "\n";
                                 }
                             });
        reusable_regions_.clear();
        const auto audit_start = detail::Clock::now();
        certifySafety(g, r); // Exhaustive, including every unknown cube, after fallback selection.
        final_audit_seconds_ = detail::elapsed(audit_start);
        const auto serialization_start = detail::Clock::now();
        const std::string summary = metrics(g, r);
        const std::string map_json = serializeRegions(r, summary);
        serialization_seconds_ = detail::elapsed(serialization_start);
        const auto file_start = detail::Clock::now();
        if (!output_.empty())
        {
            std::ofstream metrics_file(output_ + "_metrics.json"), map_file(output_ + "_map.json");
            if (!metrics_file || !map_file)
            {
                throw std::runtime_error("Cannot open output_prefix (parent directory must exist)");
            }
            metrics_file << summary << "\n";
            map_file << map_json << "\n";
            if (!metrics_file || !map_file)
            {
                throw std::runtime_error("Cannot write output JSON");
            }
        }
        output_file_seconds_ = detail::elapsed(file_start);
        const auto publish_start = detail::Clock::now();
        std_msgs::String msg;
        msg.data = summary;
        metric_pub_.publish(msg);
        msg.data = map_json;
        map_pub_.publish(msg);
        publish_seconds_ = detail::elapsed(publish_start);
        const auto visualization_start = detail::Clock::now();
        visualize(g, r);
        visualization_seconds_ = detail::elapsed(visualization_start);
        valid_cover_ = true;
        if (log_progress_)
        {
            ROS_INFO_STREAM("RESULT " << summary);
        }
        const bool reached = r.status == "target_reached";
        current_ = std::move(r);
        return reached;
    }
    int CoverNode::exitCode() const
    {
        return exit_code_;
    }
    bool CoverNode::demo() const
    {
        return mode_ == "demo";
    }
} // namespace convex_free_space
