#!/usr/bin/env python3
"""Run reproducible integration cases in a private ROS master; clean up only our master."""
import csv
import json
import os
from pathlib import Path
import subprocess
import time
import xmlrpc.client

workspace = Path(__file__).resolve().parents[3]
results = workspace / 'results'
results.mkdir(exist_ok=True)
port = int(os.environ.get('CONVEX_TEST_PORT', '11377'))
env = dict(os.environ, ROS_MASTER_URI=f'http://127.0.0.1:{port}', ROS_HOSTNAME='127.0.0.1')
proxy = xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
try:
    proxy.getPid('/convex_cover_test')
except OSError:
    pass
else:
    raise SystemExit(f'Port {port} already has a ROS master; choose CONVEX_TEST_PORT')
rows = []
with open(results / 'roscore.log', 'w') as log:
    master = subprocess.Popen(['roscore', '-p', str(port)], env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        for _ in range(100):
            try:
                proxy.getPid('/convex_cover_test')
                break
            except OSError:
                if master.poll() is not None:
                    raise RuntimeError('Private ROS master failed')
                time.sleep(.1)
        else:
            raise RuntimeError('ROS master startup timeout')
        cases = [('empty',42), ('pillars',7), ('pillars',42), ('pillars',123),
                 ('rooms',7), ('rooms',42), ('rooms',123), ('unknown',42), ('blocked',42)]
        for scene, seed in cases:
            prefix = results / f'{scene}_{seed}'
            cmd = [str(workspace/'devel/lib/convex_free_space/convex_cover_rog_node'),
                   '_map_config:='+str(workspace/'src/convex_free_space/config/rog_map.yaml'),
                   '_mode:=demo', '_scene:='+scene, '_random_seed:='+str(seed), '_exit_after_extract:=true',
                   '_output_prefix:='+str(prefix)]
            with open(str(prefix)+'.log','w') as log:
                completed = subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=180)
            data = json.loads(Path(str(prefix)+'_metrics.json').read_text())
            expected = 'no_free_space' if scene=='blocked' else 'target_reached'
            passed = data['status']==expected and completed.returncode==(2 if scene=='blocked' else 0)
            if scene!='blocked':
                passed &= data['coverage_lower_bound']>=.8-1e-12 and data['memory_ratio']<=.5
            data['passed']=passed
            rows.append(data)
            print(f"{scene:8s} seed={seed:3d} lower={data['coverage_lower_bound']:.4f} memory={data['memory_ratio']:.4f} regions={data['regions']:3d} time={data['extraction_seconds']:.3f}s {'PASS' if passed else 'FAIL'}", flush=True)
        with open(results/'summary.csv','w') as out:
            writer=csv.DictWriter(out,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        if not all(row['passed'] for row in rows):
            raise SystemExit(1)
    finally:
        master.terminate()
        try:
            master.wait(timeout=15)
        except subprocess.TimeoutExpired:
            master.kill(); master.wait()
