#include <convex_free_space/StaticGrid.h>
#include <convex_free_space/cover.hpp>
#include <convex_free_space/profile.hpp>
#include <convex_free_space/detail/timing.hpp>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace convex_free_space;

// Independent subvoxel enumeration, outside the measured path. It does not use
// CoverageTracker or any cached masks and audits rejected/budget-limited outputs too.
void auditCoverage(const Grid &grid, const Options &options, const Result &result)
{
    size_t units = 0, full = 0, centers = 0;
    const int n = options.coverage_subdivisions;
    for (size_t i = 0; i < grid.free.size(); ++i)
    {
        if (!grid.free[i])
        {
            continue;
        }
        const Vec3 center = grid.center(i);
        for (const auto &region : result.regions)
        {
            if (contains(region.planes, center))
            {
                ++centers;
                break;
            }
        }
        size_t cell = 0;
        for (int x = 0; x < n; ++x)
        {
            for (int y = 0; y < n; ++y)
            {
                for (int z = 0; z < n; ++z)
                {
                    const Vec3 point = center +
                                       grid.resolution / n * (Vec3(x, y, z) + Vec3::Constant(.5)) -
                                       Vec3::Constant(grid.resolution / 2);
                    for (const auto &region : result.regions)
                    {
                        if (contains(region.planes, point, grid.resolution / (2 * n)))
                        {
                            ++cell;
                            break;
                        }
                    }
                }
            }
        }
        units += cell;
        full += cell == size_t(n * n * n);
    }
    if (units != result.covered_volume_units || full != result.covered_voxels ||
        centers != result.center_covered_voxels ||
        result.free_voxels != size_t(std::count(grid.free.begin(), grid.free.end(), uint8_t(1))))
    {
        throw std::runtime_error("Independent coverage audit failed");
    }
}

int main(int argc, char **argv)
{
    try
    {
        if (argc < 3)
        {
            throw std::invalid_argument(
                "Usage: cover_replay snapshots.bag output.jsonl "
                "[--mode cold|reuse|reuse-only] [--repeat N] [--stride N] [--verify-coverage]");
        }
        std::string mode = "cold";
        int repeats = 1, stride = 1;
        bool verify = false;
        for (int i = 3; i < argc; ++i)
        {
            const std::string arg = argv[i];
            if (arg == "--verify-coverage")
            {
                verify = true;
            }
            else if (i + 1 >= argc)
            {
                throw std::invalid_argument("Missing option value");
            }
            else if (arg == "--mode")
            {
                mode = argv[++i];
            }
            else if (arg == "--repeat")
            {
                repeats = std::stoi(argv[++i]);
            }
            else if (arg == "--stride")
            {
                stride = std::stoi(argv[++i]);
            }
            else
            {
                throw std::invalid_argument("Unknown option: " + arg);
            }
        }
        if ((mode != "cold" && mode != "reuse" && mode != "reuse-only") || repeats < 1 ||
            stride < 1)
        {
            throw std::invalid_argument("Invalid replay mode/count");
        }
        // Match marsim_online.launch, including limits, safety and 2^3 certification.
        Options options;
        options.seed_strategy = "clearance_candidates";
        options.max_regions = 2000;
        options.max_attempts = 5000;
        std::ofstream out(argv[2]);
        if (!out)
        {
            throw std::runtime_error("Cannot open replay output");
        }
        out << std::setprecision(17);
        ros::Time::init(); // Offline bag reader: no ROS master and no wall-clock replay delays.
        for (int repeat = 0; repeat < repeats; ++repeat)
        {
            rosbag::Bag bag(argv[1], rosbag::bagmode::Read);
            rosbag::View view(bag, rosbag::TopicQuery(std::string("/rog_local/grid")));
            std::vector<Region> previous;
            std::string previous_frame;
            uint32_t previous_seq = 0;
            ros::Time previous_stamp;
            double previous_resolution = 0;
            size_t frame_index = 0, count = 0;
            for (const auto &entry : view)
            {
                auto message = entry.instantiate<convex_free_space::StaticGrid>();
                if (!message)
                {
                    throw std::runtime_error("Unexpected snapshot message type");
                }
                if (frame_index++ % stride)
                {
                    continue;
                }
                Grid grid;
                grid.lower = Vec3(message->origin.x, message->origin.y, message->origin.z);
                grid.resolution = message->resolution;
                for (int k = 0; k < 3; ++k)
                {
                    grid.size[k] = message->size[k];
                }
                grid.free.reserve(message->occupied.size());
                uint64_t hash = 14695981039346656037ULL;
                for (uint8_t blocked : message->occupied)
                {
                    if (blocked > 1)
                    {
                        throw std::runtime_error("Nonbinary snapshot");
                    }
                    grid.free.push_back(!blocked);
                    hash ^= blocked;
                    hash *= 1099511628211ULL;
                }
                grid.validate();
                if (previous_frame != message->header.frame_id ||
                    previous_seq >= message->header.seq ||
                    previous_stamp >= message->header.stamp ||
                    previous_resolution != grid.resolution)
                {
                    previous.clear();
                }
                const auto start = detail::Clock::now();
                Result result = mode == "cold" ? extract(grid, options)
                                               : extractIncremental(grid, options, previous,
                                                                    mode != "reuse-only");
                const auto audit_start = detail::Clock::now();
                certifySafety(grid, result);
                const double audit_seconds = detail::elapsed(audit_start);
                const double compute_and_audit = detail::elapsed(start);
                if ((!result.regions.empty() && result.memoryRatio() > options.max_memory_ratio) ||
                    result.regions.size() > size_t(options.max_regions) ||
                    (result.status == "target_reached" &&
                     result.coverage() + 1e-12 < options.target_coverage))
                {
                    throw std::runtime_error("Budget/target contract failed");
                }
                if (verify)
                {
                    auditCoverage(grid, options, result);
                }
                out << "{\"repeat\":" << repeat << ",\"frame_index\":" << frame_index - 1
                    << ",\"seq\":" << message->header.seq
                    << ",\"stamp\":" << message->header.stamp.toSec() << ",\"grid_hash\":\""
                    << std::hex << hash << std::dec << "\",\"mode\":\"" << mode
                    << "\",\"status\":\"" << result.status
                    << "\",\"coverage\":" << result.coverage()
                    << ",\"memory_ratio\":" << result.memoryRatio()
                    << ",\"regions\":" << result.regions.size() << ",\"planes\":" << result.planes
                    << ",\"attempts\":" << result.attempts << ",\"rejected\":" << result.rejected
                    << ",\"free_voxels\":" << result.free_voxels
                    << ",\"total_voxels\":" << grid.free.size()
                    << ",\"geometry_bytes\":" << result.map_bytes
                    << ",\"target_coverage\":" << options.target_coverage
                    << ",\"max_memory_ratio\":" << options.max_memory_ratio
                    << ",\"coverage_subdivisions\":" << options.coverage_subdivisions
                    << ",\"final_audit_seconds\":" << audit_seconds
                    << ",\"compute_and_audit_seconds\":" << compute_and_audit
                    << ",\"safety_pass\":true,\"coverage_audited\":" << (verify ? "true" : "false");
                writeProfileJson(out, result);
                out << "}\n";
                if (!out)
                {
                    throw std::runtime_error("Replay output write failed");
                }
                // A budget-limited decomposition already exhausted its useful capacity.
                // Do not carry it into another speculative pass plus cold fallback.
                previous = mode == "cold" || result.status != "target_reached"
                               ? std::vector<Region>{}
                               : std::move(result.regions);
                previous_frame = message->header.frame_id;
                previous_seq = message->header.seq;
                previous_stamp = message->header.stamp;
                previous_resolution = grid.resolution;
                ++count;
            }
            if (!count)
            {
                throw std::runtime_error("No snapshots in input bag");
            }
            std::cerr << mode << " repeat=" << repeat << " frames=" << count << '\n';
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
