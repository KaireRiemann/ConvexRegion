#!/usr/bin/env python3
"""Paired fixed-input comparison; include failures, optional source-aligned motion subset."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np


def read(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines()]


def stats(values):
    a = np.asarray(values, dtype=float)
    return dict(zip(('mean', 'p50', 'p95', 'p99', 'max'),
                    map(float, (a.mean(), *np.percentile(a, [50, 95, 99]), a.max()))))


def summarize(rows):
    total = sum(r['extraction_seconds'] for r in rows)
    phases = ['initialization_seconds', 'sampling_seconds', 'firi_seconds',
              'safety_repair_seconds', 'plane_prune_seconds', 'coverage_scan_seconds',
              'coverage_commit_seconds', 'seed_maintenance_seconds', 'center_count_seconds',
              'reuse_clip_seconds', 'reuse_validation_seconds', 'reuse_ranking_seconds', 'core_other_seconds',
              'firi_transform_seconds', 'firi_halfspace_seconds', 'firi_mvie_seconds',
              'mvie_lp_seconds', 'mvie_lbfgs_seconds', 'prune_witness_seconds', 'prune_lp_seconds']
    return {
        'samples': len(rows),
        'core_ms': stats([1000*r['extraction_seconds'] for r in rows]),
        'compute_and_audit_ms': stats([1000*r['compute_and_audit_seconds'] for r in rows]),
        'coverage': stats([r['coverage'] for r in rows]),
        'coverage_min': min(r['coverage'] for r in rows),
        'memory_ratio_max': max(r['memory_ratio'] for r in rows),
        'statuses': {s: sum(r['status'] == s for r in rows) for s in sorted({r['status'] for r in rows})},
        'joint_pass': sum(r['compute_and_audit_seconds'] < .1 and r['coverage'] >= .8 and
                          r['memory_ratio'] <= .5 for r in rows),
        'mean_regions': float(np.mean([r['regions'] for r in rows])),
        'mean_firi_calls': float(np.mean([r['firi_calls'] for r in rows])),
        'mean_reused_regions': float(np.mean([r['reused_regions'] for r in rows])),
        'cold_fallbacks': sum(r['cold_fallbacks'] for r in rows),
        'all_safety_pass': all(r['safety_pass'] for r in rows),
        'all_coverage_audited': all(r['coverage_audited'] for r in rows),
        'phases': {p: {'mean_ms': float(np.mean([1000*r[p] for r in rows])),
                       'share_core': sum(r[p] for r in rows)/total if total else 0}
                   for p in phases},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cold')
    parser.add_argument('reuse')
    parser.add_argument('--mapping')
    parser.add_argument('--bag')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    cold, reuse = read(args.cold), read(args.reuse)
    key = lambda r: (r['repeat'], r['frame_index'], r['seq'], r['stamp'], r['grid_hash'])
    if len(cold) != len(reuse) or [key(r) for r in cold] != [key(r) for r in reuse]:
        raise RuntimeError('Inputs are not paired: repeats, frame ordering or snapshots differ')
    for rows in (cold, reuse):
        if not all(r['safety_pass'] and (r['regions'] == 0 or r['memory_ratio'] <= .5) and
                   (r['status'] != 'target_reached' or r['coverage'] >= .8-1e-12) for r in rows):
            raise RuntimeError('Safety/budget/coverage contract failed')
    result = {'timing_scope': 'offline extraction + exhaustive final safety audit; excludes bag IO, '
                             'independent coverage audit, ROS serialization, visualization and mapping',
              'cold_file': str(Path(args.cold).resolve()), 'reuse_file': str(Path(args.reuse).resolve())}
    groups = {'all': list(range(len(cold)))}
    if args.mapping:
        mapping = {r['seq']: r for r in read(args.mapping)}
        if any(r['seq'] not in mapping for r in cold):
            raise RuntimeError('Mapping diagnostics are missing replay source sequences')
        if any(abs(mapping[r['seq']]['stamp']-r['stamp']) > .01
               for r in cold if r['seq'] in mapping):
            raise RuntimeError('Mapping sequence does not match source timestamps')
        groups['moving'] = [i for i, r in enumerate(cold)
                            if mapping.get(r['seq'], {}).get('moving') and
                            mapping[r['seq']]['motion_elapsed'] >= 8]
    for name, indices in groups.items():
        if not indices:
            continue
        a, b = [cold[i] for i in indices], [reuse[i] for i in indices]
        sa, sb = summarize(a), summarize(b)
        result[name] = {'cold': sa, 'reuse': sb,
                       'core_mean_speedup': sa['core_ms']['mean']/sb['core_ms']['mean'],
                       'core_p95_change_percent': 100*(sb['core_ms']['p95']/sa['core_ms']['p95']-1),
                       'lost_target_frames': [x['seq'] for x, y in zip(a, b)
                                              if x['status'] == 'target_reached' and y['status'] != 'target_reached'],
                       'gained_target_count': sum(x['status'] != 'target_reached' and
                                                 y['status'] == 'target_reached' for x, y in zip(a, b))}
    if args.bag:
        digest = hashlib.sha256()
        with open(args.bag, 'rb') as stream:
            for block in iter(lambda: stream.read(1024*1024), b''):
                digest.update(block)
        result['bag_sha256'] = digest.hexdigest()
    Path(args.output).write_text(json.dumps(result, indent=2)+'\n')
    if any(result[name]['lost_target_frames'] for name in groups if name in result):
        raise RuntimeError('Reuse lost cold-baseline target frames; inspect comparison.json')
    for name in groups:
        if name in result:
            r = result[name]
            print(name, 'samples=', r['cold']['samples'], 'core mean ms=',
                  round(r['cold']['core_ms']['mean'], 3), '->', round(r['reuse']['core_ms']['mean'], 3),
                  'P95=', round(r['cold']['core_ms']['p95'], 3), '->', round(r['reuse']['core_ms']['p95'], 3),
                  'lost targets=', len(r['lost_target_frames']))


if __name__ == '__main__':
    main()
