#include <convex_free_space/ros/cover_node.hpp>
#include <convex_free_space/profile.hpp>
#include <sys/resource.h>
#include <iomanip>
#include <sstream>
namespace convex_free_space
{
    std::string CoverNode::metrics(const Grid &grid, const Result &result)
    {
        struct rusage usage{};
        getrusage(RUSAGE_SELF, &usage);
        const double voxel_volume = grid.resolution * grid.resolution * grid.resolution;
        const double free_volume = result.free_voxels * voxel_volume;
        const double covered_free_volume =
            double(result.covered_volume_units) / result.volume_units_per_voxel * voxel_volume;
        std::ostringstream s;
        s << std::setprecision(17);
        s << "{\"status\":\"" << result.status << "\",\"scene\":\"" << scene_ << "\",\"mode\":\""
          << mode_ << "\",\"free_voxels\":" << result.free_voxels
          << ",\"covered_full_voxels\":" << result.covered_voxels
          << ",\"covered_volume_units\":" << result.covered_volume_units
          << ",\"volume_units_per_voxel\":" << result.volume_units_per_voxel
          << ",\"source_seq\":" << source_seq_ << ",\"source_stamp\":" << source_stamp_.toSec()
          << ",\"input_source\":\"" << input_source_ << "\""
          << ",\"coverage_basis\":\"free_space\""
          << ",\"total_voxels\":" << grid.free.size()
          << ",\"blocked_voxels\":" << grid.free.size() - result.free_voxels
          << ",\"total_volume_m3\":" << grid.free.size() * voxel_volume
          << ",\"free_volume_m3\":" << free_volume
          << ",\"covered_free_volume_lower_bound_m3\":" << covered_free_volume
          << ",\"free_space_coverage_lower_bound\":" << result.freeSpaceCoverage()
          << ",\"adaptive_coverage\":" << (options_.adaptive_coverage ? "true" : "false")
          << ",\"base_coverage_subdivisions\":" << options_.coverage_subdivisions
          << ",\"coverage_subdivisions\":" << (options_.adaptive_coverage ?
                 options_.boundary_subdivisions : options_.coverage_subdivisions)
          << ",\"whole_voxel_union_coverage\":"
          << (result.free_voxels ? double(result.covered_voxels) / result.free_voxels : 0)
          << ",\"coverage_lower_bound\":" << result.freeSpaceCoverage() << ",\"center_coverage\":"
          << (result.free_voxels ? double(result.center_covered_voxels) / result.free_voxels : 0)
          << ",\"regions\":" << result.regions.size()
          << ",\"planes_removed\":" << result.planes_removed << ",\"planes\":" << result.planes
          << ",\"attempts\":" << result.attempts << ",\"rejected\":" << result.rejected
          << ",\"geometry_owned_bytes\":" << result.map_bytes
          << ",\"memory_ratio_uint8\":" << double(result.map_bytes) / grid.free.size()
          << ",\"memory_ratio_float32\":" << double(result.map_bytes) / (4 * grid.free.size())
          << ",\"boundary_seed_attempts\":" << result.boundary_seed_attempts
          << ",\"prefer_uncovered_centers\":"
          << (options_.prefer_uncovered_centers ? "true" : "false")
          << ",\"grid_baseline_bytes\":" << result.grid_bytes
          << ",\"memory_ratio\":" << result.memoryRatio()
          << ",\"roi_float_probability_bytes\":" << 4 * grid.free.size()
          << ",\"rog_probability_buffer_bytes\":" << rogBytes()
          << ",\"memory_ratio_rog\":";
        if (rogBytes())
            s << double(result.map_bytes) / rogBytes();
        else
            s << "null";
        s << ",\"memory_ratio_roi\":" << result.memoryRatio()
          << ",\"process_peak_rss_kib\":" << usage.ru_maxrss << ",\"seed_strategy\":\""
          << options_.seed_strategy << "\",\"seed_draws\":" << result.seed_draws
          << ",\"obstacle_rejections\":" << result.obstacle_rejections
          << ",\"covered_rejections\":" << result.covered_rejections
          << ",\"used_rejections\":" << result.used_rejections
          << ",\"seed_candidates\":" << options_.seed_candidates << ",\"map_seed\":" << map_seed_
          << ",\"grid_hash\":\"" << grid_hash_
          << "\",\"generation_seconds\":" << generation_seconds_ << ",\"clearance\":" << clearance_
          << ",\"grid_size\":[" << grid.size.x() << "," << grid.size.y() << "," << grid.size.z()
          << "]"
          << ",\"grid_origin\":[" << grid.lower.x() << "," << grid.lower.y() << ","
          << grid.lower.z() << "]"
          << ",\"resolution\":" << grid.resolution << ",\"random_seed\":" << options_.random_seed
          << ",\"target_coverage\":" << options_.target_coverage
          << ",\"overlap_penalty\":" << options_.overlap_penalty
          << ",\"overlap_halo\":" << options_.overlap_halo
          << ",\"max_memory_ratio\":" << options_.max_memory_ratio;
        s << ",\"region_shortcut\":" << (options_.region_shortcut ? "true" : "false")
          << ",\"shortcut_preserve_double\":" << (options_.shortcut_preserve_double ? "true" : "false");
        s << ",\"column_separation\":" << (options_.column_separation ? "true" : "false")
          << ",\"refill_candidates\":" << options_.refill_candidates;
        writeProfileJson(s, result);
        s << ",\"reuse_regions_enabled\":" << (reuse_regions_ ? "true" : "false") << "}";
        return s.str();
    }
    std::string CoverNode::serializeRegions(const Result &r, const std::string &summary)
    {
        std::ostringstream json;
        json << std::setprecision(17) << "{\"metrics\":" << summary << ",\"frame_id\":\"" << frame_
             << "\",\"halfspace_convention\":\"nx*x+ny*y+nz*z+d<=0\",\"regions\":[";
        for (size_t i = 0; i < r.regions.size(); ++i)
        {
            if (i)
            {
                json << ",";
            }
            const auto &region = r.regions[i];
            json << "{\"seed\":[" << region.seed.x() << "," << region.seed.y() << ","
                 << region.seed.z() << "],\"planes\":[";
            for (int j = 0; j < region.planes.rows(); ++j)
            {
                if (j)
                {
                    json << ",";
                }
                json << "[";
                for (int k = 0; k < 4; ++k)
                {
                    if (k)
                    {
                        json << ",";
                    }
                    json << region.planes(j, k);
                }
                json << "]";
            }
            json << "]}";
        }
        json << "]}";
        return json.str();
    }
    void CoverNode::publishTiming(const ros::WallTime &callback_start, double input_age_ms)
    {
        std::ostringstream t;
        t << std::setprecision(17) << "{\"seq\":" << source_seq_
          << ",\"stamp\":" << source_stamp_.toSec() << ",\"status\":\"" << current_.status
          << "\",\"core_ms\":" << current_.seconds * 1000
          << ",\"processing_ms\":" << (ros::WallTime::now() - callback_start).toSec() * 1000
          << ",\"input_age_ms\":" << input_age_ms
          << ",\"source_to_output_ms\":" << (ros::Time::now() - source_stamp_).toSec() * 1000
          << ",\"coverage\":" << current_.freeSpaceCoverage()
          << ",\"memory_ratio\":" << current_.memoryRatio()
          << ",\"regions\":" << current_.regions.size()
          << ",\"input_conversion_ms\":" << input_conversion_seconds_ * 1000
          << ",\"snapshot_copy_ms\":" << snapshot_copy_seconds_ * 1000
          << ",\"final_audit_ms\":" << final_audit_seconds_ * 1000
          << ",\"serialization_ms\":" << serialization_seconds_ * 1000
          << ",\"output_file_ms\":" << output_file_seconds_ * 1000
          << ",\"visualization_ms\":" << visualization_seconds_ * 1000
          << ",\"publish_ms\":" << publish_seconds_ * 1000 << "}";
        std_msgs::String timing;
        timing.data = t.str();
        timing_pub_.publish(timing);
    }
} // namespace convex_free_space
