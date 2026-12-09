# Fixed-snapshot replay and certified region reuse

The online launch exposes `reuse_regions:=true|false` and defaults to **false**.
Reuse is opt-in because the paired benchmark found lower average/median work but
higher tail latency from cold fallback. Use `reuse_regions:=true` to enable it,
or `benchmark_marsim.py --reuse` for a live integration run. Static demos keep the cold
extractor unless explicitly routed through the ROG online path. The core API
`extract(grid, options)` remains the deterministic cold baseline; the existing
geometry fingerprint must remain unchanged.

## Recording and replay

Run inside the ROS Noetic container, from this workspace with `devel/setup.bash`
sourced. Use a new output name for each capture; the benchmark owns only its
private ROS master (port 11383).

```bash
python3 src/convex_free_space/scripts/benchmark_marsim.py \
  --name fixed_inputs --speed 2 --duration 40 --record-snapshots --cold

python3 src/convex_free_space/scripts/benchmark_replay.py \
  results/marsim_online/fixed_inputs/snapshots.bag \
  --mapping results/marsim_online/fixed_inputs/mapping.jsonl \
  --output results/fixed_comparison --repeats 3 --verify-coverage
```

`snapshots.bag` contains complete `/rog_local/grid` messages, including dimensions,
origin, resolution, frame, timestamp and every occupied/unknown bit. A zero bit
means known free after inflation. Raw snapshots are recorded independently of
which snapshots the online extractor manages to process. The capture summary
reports whether recorded sequence numbers exactly match mapping diagnostics.

`cover_replay` needs no ROS master or simulator. It processes every recorded
snapshot sequentially with a fresh history at each repeat. `--stride 3` provides
a separate missed-snapshot experiment. The paired benchmark alternates cold and
reuse execution order, checks identical counts, coverage and storage across repetitions,
checks snapshot identity across methods, and records the bag and source SHA256.
Defaults match the online launch: 80% target, 50% of float32 ROI payload, 2^3
subvoxels, 16 seed candidates, 3 FIRI rounds, seed 42, 2000 regions, 5000 attempts.
Custom capture targets do not automatically change replay options.

The measured `compute_and_audit_seconds` includes extraction (including all
fallback work) and the exhaustive final safety certificate. Bag deserialization,
JSON output, independent coverage enumeration, ROS transport, visualization and
ROG mapping are excluded. It is **not** online callback or sensor-to-output
latency. All completed input frames, including no-free and memory-budget failures,
remain in the all-frame statistics. The moving subset is joined to source sequence
and checked against timestamps. Independent coverage audits run separately after
the timed repetitions and must reproduce the measured outputs.

## Reuse contract

Only the last successful decomposition is offered for reuse; a failed or
budget-limited frame clears the reuse proposals for the next frame. Frame changes,
non-forward sequence/time, and resolution changes also clear proposals. Sequence
gaps are allowed because every proposed region is checked against **all** current
blocked voxels, not merely an assumed adjacent-frame change set.

Old regions are ranked using at most 512 deterministic samples of current free
centers per region. This estimate only orders/filters proposals; it never certifies
coverage or safety. At most 16 regions and at most half the previous region count
(with a minimum of one) are retained. This keeps small historical pieces from
crowding out new larger regions. Each candidate then:

1. Intersects with the six current ROI bounds. Exact parallel axis faces are
   merged without dropping other constraints. Seeds outside the ROI are discarded.
2. Checks every current blocked cube. A newly intersecting cube adds a separating
   face using the same seed-to-cube support construction as fresh inflation. A
   blocked seed invalidates the candidate. Added faces only shrink geometry.
3. Computes the exact marginal certified subvoxel volume using newly initialized
   coverage masks and the **current** free-space denominator.
4. Requires marginal volume per byte to meet the target's average budget density,
   checks the unchanged owned-geometry budget, and updates masks and seed pools.

The normal sampler/FIRI loop fills the remainder. If this pass misses the target,
a cold pass runs once. The result with higher certified volume is retained (smaller
geometry breaks ties). Thus a cold baseline that reaches the target cannot be
turned into a target failure by reuse. Failed cold cases remain explicit failures;
there is no claim that every input is representable under the existing budget.

Every published or replayed result receives the same exhaustive whole-cube safety
audit, including unknown cells. Coverage remains the de-duplicated 2^3-subvoxel
lower bound. Geometry remains double-precision halfspaces with retained seed and
object/capacity bytes counted. Prior proposals, maps and coverage arrays are working
memory, not part of the retained output payload, as in the original budget model.
There is no new hard real-time guarantee; fallback can increase tail latency.

## Timing hierarchy

Core disjoint buckets are `initialization_seconds`, `sampling_seconds`,
`inflation_seconds`, `coverage_scan_seconds`, `coverage_commit_seconds`,
`seed_maintenance_seconds`, `center_count_seconds`, `reuse_ranking_seconds`,
`reuse_clip_seconds`, `reuse_validation_seconds` (includes new-blocker repair),
and `core_other_seconds`.

- Inflation contains `firi_seconds`, `safety_repair_seconds`, `plane_prune_seconds`.
- FIRI contains transform, halfspace construction and MVIE timers. MVIE contains
  its interior LP and L-BFGS timers. The last FIRI round does not run MVIE.
- Pruning contains witness maintenance and LP assembly/solve timers.
- `fallback_seconds` overlaps the above buckets; all timers and `firi_calls`,
  `mvie_calls`, `prune_lp_calls` include **both** attempts when fallback runs.
- `attempts`, `rejected`, region/plane counts and coverage describe the selected
  output pass. `reused_regions` counts retained reuse regions; reuse rejection and
  repair counters describe the attempted reuse pass even if cold output wins.

Do not add parent and child timers together. Live `/convex_cover/timing` additionally
reports input conversion, snapshot copy, final audit, serialization, file output,
visualization and map/metrics publication. Marker publication is included in
visualization. Retaining the old RViz display still does not authorize old planning
geometry: map invalidation/version behavior is preserved.

The snapshot diagnostic sequence now starts at zero, matching roscpp's actual
outgoing Header.seq. Older captures had one-based mapping diagnostics; those must
not be joined by sequence without correcting their correspondence. Timestamps are
now serialized with 17 significant digits.

## Verification

```bash
cd build/convex_free_space
ctest --output-on-failure
```

Tests cover unchanged inputs, shifted ROI/missed snapshots, new blockers at and
away from old seeds, nonfinite proposals, no-free maps, budget fallback and 1/2/4
subvoxel levels. Coverage is independently enumerated; six LP support queries check
that reused output remains inside the current ROI. The cold geometry fingerprint
is unchanged. Replay separately certifies every blocked cube in every frame and
can independently enumerate every free subvoxel with `--verify-coverage`.
