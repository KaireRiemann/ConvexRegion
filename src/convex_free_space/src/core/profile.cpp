#include <convex_free_space/profile.hpp>
namespace convex_free_space
{
    void writeProfileJson(std::ostream &out, const Result &r)
    {
        out << ",\"extraction_seconds\":" << r.seconds;
        out << ",\"sampling_seconds\":" << r.sampling_seconds;
        out << ",\"inflation_seconds\":" << r.inflation_seconds;
        out << ",\"coverage_scan_seconds\":" << r.coverage_update_seconds;
        out << ",\"w_calls\":" << r.w_calls << ",\"w_seconds\":" << r.w_seconds;
        out << ",\"firi_seconds\":" << r.firi_seconds;
        out << ",\"safety_repair_seconds\":" << r.safety_repair_seconds;
        out << ",\"plane_prune_seconds\":" << r.plane_prune_seconds;
        out << ",\"initialization_seconds\":" << r.initialization_seconds;
        out << ",\"seed_maintenance_seconds\":" << r.seed_maintenance_seconds;
        out << ",\"coverage_commit_seconds\":" << r.coverage_commit_seconds;
        out << ",\"center_count_seconds\":" << r.center_count_seconds;
        out << ",\"reuse_ranking_seconds\":" << r.reuse_ranking_seconds;
        out << ",\"reuse_clip_seconds\":" << r.reuse_clip_seconds;
        out << ",\"reuse_validation_seconds\":" << r.reuse_validation_seconds;
        out << ",\"firi_transform_seconds\":" << r.firi_transform_seconds;
        out << ",\"firi_halfspace_seconds\":" << r.firi_halfspace_seconds;
        out << ",\"firi_mvie_seconds\":" << r.firi_mvie_seconds;
        out << ",\"mvie_lp_seconds\":" << r.mvie_lp_seconds;
        out << ",\"mvie_lbfgs_seconds\":" << r.mvie_lbfgs_seconds;
        out << ",\"prune_witness_seconds\":" << r.prune_witness_seconds;
        out << ",\"prune_lp_seconds\":" << r.prune_lp_seconds;
        out << ",\"fallback_seconds\":" << r.fallback_seconds;
        out << ",\"column_rounds\":" << r.column_rounds;
        out << ",\"column_fallbacks\":" << r.column_fallbacks;
        out << ",\"column_round_seconds\":" << r.column_round_seconds;
        out << ",\"firi_calls\":" << r.firi_calls;
        out << ",\"mvie_calls\":" << r.mvie_calls;
        out << ",\"prune_lp_calls\":" << r.prune_lp_calls;
        out << ",\"reuse_considered\":" << r.reuse_considered;
        out << ",\"reused_regions\":" << r.reused_regions;
        out << ",\"reuse_invalid\":" << r.reuse_invalid;
        out << ",\"reuse_no_gain\":" << r.reuse_no_gain;
        out << ",\"reuse_budget_skipped\":" << r.reuse_budget_skipped;
        out << ",\"reuse_low_gain\":" << r.reuse_low_gain;
        out << ",\"reuse_repair_planes\":" << r.reuse_repair_planes;
        out << ",\"cold_fallbacks\":" << r.cold_fallbacks;
        out << ",\"shortcut_seconds\":" << r.shortcut_seconds
            << ",\"shortcut_passes\":" << r.shortcut_passes
            << ",\"shortcut_removed\":" << r.shortcut_removed
            << ",\"shortcut_bytes_freed\":" << r.shortcut_bytes_freed
            << ",\"shortcut_bridge_skips\":" << r.shortcut_bridge_skips
            << ",\"shortcut_refill_regions\":" << r.shortcut_refill_regions;
        out << ",\"repair_column_hits\":" << r.repair_column_hits;
        out << ",\"repair_voxels_skipped\":" << r.repair_voxels_skipped;
        out << ",\"witness_column_hits\":" << r.witness_column_hits;
        out << ",\"witness_splits\":" << r.witness_splits;
        out << ",\"refill_evaluated\":" << r.refill_evaluated;
        out << ",\"refill_over_budget\":" << r.refill_over_budget;
        out << ",\"boundary_seconds\":" << r.boundary_seconds
            << ",\"boundary_updates\":" << r.boundary_updates
            << ",\"boundary_extra_units\":" << r.boundary_extra_units
            << ",\"base_coverage_lower_bound\":" << r.base_coverage;
        out << ",\"prune_unproven\":" << r.prune_unproven;
        const double leaves = r.initialization_seconds + r.sampling_seconds + r.inflation_seconds +
                              r.coverage_update_seconds + r.coverage_commit_seconds +
                              r.seed_maintenance_seconds + r.center_count_seconds +
                              r.reuse_clip_seconds + r.reuse_validation_seconds +
                              r.reuse_ranking_seconds + r.shortcut_seconds + r.boundary_seconds;
        out << ",\"core_other_seconds\":" << r.seconds - leaves;
    }
} // namespace convex_free_space
