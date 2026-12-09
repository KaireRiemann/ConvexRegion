#include <rog_map_ros/rog_map_ros1.hpp>
#include <convex_free_space/StaticGrid.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>
#include <std_msgs/String.h>
#include <iomanip>
#include <sstream>

class SnapshotMap : public rog_map::ROGMapROS
{
public:
    using rog_map::ROGMapROS::ROGMapROS;
    size_t probabilityBytes() const
    {
        return occupancy_buffer_.capacity() * sizeof(float);
    }
};
class ROGSnapshotNode
{
    ros::NodeHandle nh_, pnh_{"~"};
    std::unique_ptr<SnapshotMap> map_;
    message_filters::Subscriber<sensor_msgs::PointCloud2> cloud_;
    message_filters::Subscriber<nav_msgs::Odometry> odom_;
    using Policy =
        message_filters::sync_policies::ExactTime<sensor_msgs::PointCloud2, nav_msgs::Odometry>;
    std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
    ros::Publisher grid_pub_, timing_pub_, roi_pub_;
    uint32_t revision_{0};
    struct Snapshot
    {
        convex_free_space::StaticGrid grid;
        rog_map::Vec3f upper;
        size_t free{0};
        size_t occupied{0};
        size_t unknown{0};
    };

    void publishRoi(const std_msgs::Header &header, const rog_map::Vec3f &lo,
                    const rog_map::Vec3f &hi)
    {
        visualization_msgs::Marker roi;
        roi.header = header;
        roi.ns = "visualization_range";
        roi.id = 0;
        roi.type = roi.LINE_LIST;
        roi.action = roi.ADD;
        roi.pose.orientation.w = 1;
        roi.scale.x = 0.045;
        roi.color.r = 0.1;
        roi.color.g = 0.45;
        roi.color.b = 0.65;
        roi.color.a = 1;
        for (int i = 0; i < 8; ++i)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                if (!(i & (1 << axis)))
                {
                    for (int vertex : {i, i | (1 << axis)})
                    {
                        geometry_msgs::Point v;
                        v.x = (vertex & 1) ? hi.x() : lo.x();
                        v.y = (vertex & 2) ? hi.y() : lo.y();
                        v.z = (vertex & 4) ? hi.z() : lo.z();
                        roi.points.push_back(v);
                    }
                }
            }
        }
        roi_pub_.publish(roi);
    }

    bool buildSnapshot(const std_msgs::Header &header, const rog_map::Vec3f &lo,
                       const rog_map::Vec3f &hi, int inflation_step, Snapshot &snapshot)
    {
        const double res = map_->getInfResolution();
        rog_map::Vec3i low, high;
        map_->infMapPosToGlobalIndex(lo, low);
        map_->infMapPosToGlobalIndex(hi, high);
        rog_map::Vec3f first, last;
        map_->infMapGlobalIndexToPos(low, first);
        map_->infMapGlobalIndexToPos(high, last);
        // Keep only full inflated voxels inside that visualization box.
        for (int k = 0; k < 3; ++k)
        {
            while (first[k] - res / 2 < lo[k] - 1e-8)
            {
                ++low[k];
                first[k] += res;
            }
            while (last[k] + res / 2 > hi[k] + 1e-8)
            {
                --high[k];
                last[k] -= res;
            }
        }
        const rog_map::Vec3i size = high - low + rog_map::Vec3i::Ones();
        if (size.minCoeff() <= 0)
        {
            return false;
        }
        auto &msg = snapshot.grid;
        msg.header = header;
        // roscpp assigns outgoing Header.seq starting at zero. Keep diagnostics
        // on that same sequence, rather than the previous one-based counter.
        msg.header.seq = revision_++;
        msg.resolution = res;
        msg.origin.x = first.x() - res / 2;
        msg.origin.y = first.y() - res / 2;
        msg.origin.z = first.z() - res / 2;
        for (int k = 0; k < 3; ++k)
        {
            msg.size[k] = size[k];
        }
        msg.scene = "marsim_known_free";
        msg.clearance = inflation_step * res;
        msg.occupied.resize(size_t(size.x()) * size.y() * size.z());
        size_t index = 0;
        for (int x = 0; x < size.x(); ++x)
        {
            for (int y = 0; y < size.y(); ++y)
            {
                for (int z = 0; z < size.z(); ++z)
                {
                    const rog_map::Vec3f point = first + res * rog_map::Vec3f(x, y, z);
                    const bool known_free = map_->insideLocalMap(point) &&
                                            map_->isKnownFree(point) &&
                                            map_->isKnownFreeInflate(point);
                    msg.occupied[index++] = !known_free;
                    if (known_free)
                    {
                        ++snapshot.free;
                    }
                    else if (map_->isOccupiedInflate(point))
                    {
                        ++snapshot.occupied;
                    }
                    else
                    {
                        ++snapshot.unknown;
                    }
                }
            }
        }
        snapshot.upper = last + rog_map::Vec3f::Constant(res / 2);
        return true;
    }

    void publishTiming(const Snapshot &snapshot, const geometry_msgs::Point &position,
                       const rog_map::Vec3f &lo, const rog_map::Vec3f &hi, size_t point_count,
                       double update_ms)
    {
        const auto &msg = snapshot.grid;
        std::ostringstream s;
        s << std::setprecision(17) << "{\"seq\":" << msg.header.seq
          << ",\"stamp\":" << msg.header.stamp.toSec() << ",\"points\":" << point_count
          << ",\"free\":" << snapshot.free << ",\"occupied_inflated\":" << snapshot.occupied
          << ",\"unknown_or_blocked\":" << snapshot.unknown << ",\"map_update_ms\":" << update_ms
          << ",\"map_and_snapshot_ms\":" << msg.generation_seconds * 1000
          << ",\"probability_bytes\":" << map_->probabilityBytes() << ",\"position\":["
          << position.x << "," << position.y << "," << position.z << "]"
          << ",\"visualization_min\":[" << lo.x() << "," << lo.y() << "," << lo.z()
          << "],\"visualization_max\":[" << hi.x() << "," << hi.y() << "," << hi.z() << "]"
          << ",\"snapshot_min\":[" << msg.origin.x << "," << msg.origin.y << "," << msg.origin.z
          << "],\"snapshot_max\":[" << snapshot.upper.x() << "," << snapshot.upper.y() << ","
          << snapshot.upper.z() << "]}";
        std_msgs::String timing;
        timing.data = s.str();
        timing_pub_.publish(timing);
    }

    void update(const sensor_msgs::PointCloud2::ConstPtr &scan,
                const nav_msgs::Odometry::ConstPtr &odom)
    {
        if (scan->header.frame_id != "world" || odom->header.frame_id != "world")
        {
            ROS_ERROR_THROTTLE(1, "Expected world-frame MARSIM input");
            return;
        }
        const auto start = ros::WallTime::now();
        const auto &p = odom->pose.pose.position;
        const auto &q = odom->pose.pose.orientation;
        rog_map::Vec3f pos(p.x, p.y, p.z);
        rog_map::PointCloud cloud;
        pcl::fromROSMsg(*scan, cloud);
        if (cloud.empty())
        {
            return;
        }
        map_->updateMap(cloud, {pos, rog_map::Quatf(q.w, q.x, q.y, q.z)});
        const double update_ms = (ros::WallTime::now() - start).toSec() * 1000;
        const auto cfg = map_->getMapConfig();
        // Exactly the box used by ROGMapROS::vizCallback, including local-map/height clipping.
        rog_map::Vec3f lo = pos - cfg.visualization_range / 2,
                       hi = pos + cfg.visualization_range / 2;
        map_->boundBoxByLocalMap(lo, hi);
        if ((hi - lo).minCoeff() <= 0)
        {
            return;
        }
        publishRoi(scan->header, lo, hi);
        Snapshot snapshot;
        if (!buildSnapshot(scan->header, lo, hi, cfg.inflation_step, snapshot))
        {
            return;
        }
        auto &msg = snapshot.grid;
        msg.generation_seconds = (ros::WallTime::now() - start).toSec();
        grid_pub_.publish(msg);
        publishTiming(snapshot, p, lo, hi, cloud.size(), update_ms);
    }

public:
    ROGSnapshotNode()
    {
        std::string config;
        pnh_.param<std::string>("map_config", config, "");
        map_.reset(new SnapshotMap(pnh_, config));
        if (std::abs(map_->getResolution() - map_->getInfResolution()) > 1e-8)
        {
            throw std::runtime_error(
                "Online snapshot currently requires equal probability/inflation resolutions");
        }
        roi_pub_ = pnh_.advertise<visualization_msgs::Marker>("roi", 1, true);
        grid_pub_ = pnh_.advertise<convex_free_space::StaticGrid>("grid", 1, true);
        timing_pub_ = pnh_.advertise<std_msgs::String>("timing", 100);
        cloud_.subscribe(nh_, "cloud", 5);
        odom_.subscribe(nh_, "odom", 200);
        sync_.reset(new message_filters::Synchronizer<Policy>(Policy(200), cloud_, odom_));
        sync_->registerCallback(boost::bind(&ROGSnapshotNode::update, this, _1, _2));
    }
};
int main(int argc, char **argv)
{
    ros::init(argc, argv, "rog_local");
    try
    {
        ROGSnapshotNode node;
        ros::spin();
    }
    catch (const std::exception &e)
    {
        ROS_FATAL_STREAM(e.what());
        return 1;
    }
    return 0;
}
