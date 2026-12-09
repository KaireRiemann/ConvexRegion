#!/usr/bin/env python3
"""Serial paired replay, alternating execution order and resetting history each trial."""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path


def main():
    ws = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mapping', type=Path)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--stride', type=int, default=1)
    parser.add_argument('--verify-coverage', action='store_true')
    parser.add_argument('--executable', type=Path,
                        default=ws/'devel/lib/convex_free_space/cover_replay')
    args = parser.parse_args()
    if args.repeats < 1 or args.stride < 1:
        parser.error('repeats and stride must be positive')
    args.output.mkdir(parents=True, exist_ok=False)
    collected = {mode: [] for mode in ['cold', 'reuse']}
    for trial in range(args.repeats):
        for mode in (['cold', 'reuse'] if trial % 2 == 0 else ['reuse', 'cold']):
            output = args.output/f'{mode}_{trial}.jsonl'
            print(f'trial={trial} mode={mode}', flush=True)
            subprocess.run([str(args.executable), str(args.bag), str(output), '--mode', mode,
                            '--stride', str(args.stride)], check=True)
            rows = [json.loads(s) for s in output.read_text().splitlines()]
            for row in rows:
                row['repeat'] = trial
            # A repeat must reproduce counts, coverage and storage, not timings.
            signature = lambda r: (r['seq'], r['grid_hash'], r['status'], r['coverage'],
                                   r['regions'], r['planes'], r['geometry_bytes'])
            if trial and [signature(r) for r in rows] != [signature(r) for r in collected[mode][0]]:
                raise RuntimeError('Replay counts/coverage/storage differ across trials')
            collected[mode].append(rows)
    for mode, trials in collected.items():
        with (args.output/f'{mode}.jsonl').open('w') as stream:
            for rows in trials:
                for row in rows:
                    stream.write(json.dumps(row)+'\n')
    compare = [sys.executable, str(Path(__file__).with_name('compare_replay.py')),
               str(args.output/'cold.jsonl'), str(args.output/'reuse.jsonl'),
               '--bag', str(args.bag), '--output', str(args.output/'comparison.json')]
    if args.mapping:
        compare += ['--mapping', str(args.mapping)]
    subprocess.run(compare, check=True)
    if args.verify_coverage:
        for mode in ['cold', 'reuse']:
            output = args.output/f'audit_{mode}.jsonl'
            print(f'independent coverage audit mode={mode}', flush=True)
            subprocess.run([str(args.executable), str(args.bag), str(output), '--mode', mode,
                            '--stride', str(args.stride), '--verify-coverage'], check=True)
            rows = [json.loads(s) for s in output.read_text().splitlines()]
            expected = collected[mode][0]
            if not all(r['coverage_audited'] for r in rows) or len(rows) != len(expected) or \
                    any(signature(r) != signature(e) for r, e in zip(rows, expected)):
                raise RuntimeError('Coverage audit did not reproduce measured outputs')
    source_files = list((ws/'src/convex_free_space/src').rglob('*.cpp')) + \
                   list((ws/'src/convex_free_space/include').rglob('*.hpp'))
    digest = hashlib.sha256()
    for path in sorted(source_files):
        digest.update(str(path.relative_to(ws)).encode())
        digest.update(path.read_bytes())
    manifest = {'source_sha256': digest.hexdigest(), 'bag': str(args.bag.resolve()),
                'repeats': args.repeats, 'stride': args.stride,
                'independent_coverage_audit': args.verify_coverage,
                'executable': str(args.executable.resolve())}
    (args.output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')


if __name__ == '__main__':
    main()
