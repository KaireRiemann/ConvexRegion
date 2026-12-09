#!/usr/bin/env python3
"""Use identical kr_param_map snapshots to compare seed selectors, without ROG."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xmlrpc.client
import yaml

parser=argparse.ArgumentParser()
parser.add_argument('--quick',action='store_true')
parser.add_argument('--output',type=Path,help='Preserve previous benchmark results by selecting another directory')
parser.add_argument('--bytes-per-voxel',type=int,default=4)
parser.add_argument('--coverage-subdivisions',type=int,default=2)
args=parser.parse_args()
ws=Path(__file__).resolve().parents[3]
package=ws/'src/convex_free_space'
results=args.output or ws/('results/kr_'+str(args.bytes_per_voxel)+'byte_sub'+str(args.coverage_subdivisions));results.mkdir(parents=True,exist_ok=True)
port=int(os.environ.get('CONVEX_TEST_PORT','11377'))
os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}',ROS_HOSTNAME='127.0.0.1')
proxy=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
try: proxy.getPid('/kr_benchmark')
except OSError: pass
else: raise SystemExit(f'ROS master already on {port}, choose CONVEX_TEST_PORT')
procs=[];logs=[];rows=[]
def start(cmd,name):
    log=open(results/(name+'.log'),'w');logs.append(log)
    proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT);procs.append(proc);return proc

def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=15)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()

def save_summary():
    if rows:
        with open(results/('summary_quick.csv' if args.quick else 'summary.csv'),'w') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)

try:
    master=start(['roscore','-p',str(port)],'master')
    for _ in range(100):
        try:proxy.getPid('/kr_benchmark');break
        except OSError:time.sleep(.1)
    else:raise RuntimeError('Master did not start')
    import rospy
    from convex_free_space.msg import StaticGrid
    from std_srvs.srv import Trigger
    rospy.init_node('kr_benchmark',disable_signals=True)
    scenes=['empty','forest','gates','mixed','ellipsoids','polyhedra','dense']
    map_seeds=[1] if args.quick else [1,7]
    strategies=['uniform_uncovered'] if args.quick else ['uniform_uncovered','rejection','clearance_candidates']
    for scene in scenes:
        for map_seed in map_seeds:
            source_name=f'{scene}_map{map_seed}'
            config=yaml.safe_load((package/'config/scenes'/f'{scene}.yaml').read_text())
            config.update(map_seed=map_seed,scene=scene,clearance=0.0,output_prefix=str(results/source_name))
            rospy.set_param('/environment',config)
            generator=start([str(ws/'devel/lib/convex_free_space/kr_map_node'),'__name:=environment'],source_name)
            snapshot=rospy.wait_for_message('/environment/grid',StaticGrid,timeout=90)
            assert snapshot.map_seed==map_seed and snapshot.scene==scene
            fingerprint=hashlib.sha256(bytes(snapshot.occupied)).hexdigest()
            if scene=='mixed' and map_seed==1:
                rospy.wait_for_service('/environment/regenerate',timeout=5)
                assert rospy.ServiceProxy('/environment/regenerate',Trigger)().success
                repeat=rospy.wait_for_message('/environment/grid',StaticGrid,timeout=10)
                assert bytes(repeat.occupied)==bytes(snapshot.occupied),'Map seed is not reproducible'
                print('MAP REPRODUCIBILITY PASS',flush=True)
            for strategy in strategies:
                name=source_name+'_'+strategy
                prefix=results/name
                cmd=[str(ws/'devel/lib/convex_free_space/convex_cover_node'),
                    '__name:=convex_cover','environment_grid:=/environment/grid',
                    '_mode:=static','_max_regions:=2000','_max_attempts:=5000','_random_seed:=42','_seed_strategy:='+strategy,
                    '_coverage_subdivisions:='+str(args.coverage_subdivisions), '_grid_bytes_per_voxel:='+str(args.bytes_per_voxel), '_exit_after_extract:=true','_output_prefix:='+str(prefix)]
                proc=start(cmd,name)
                try:code=proc.wait(timeout=180)
                except subprocess.TimeoutExpired:stop(proc);raise RuntimeError('Extraction timed out: '+name)
                if code not in (0,2):raise RuntimeError(f'{name} failed with exit {code}; inspect its log')
                data=json.loads(Path(str(prefix)+'_metrics.json').read_text())
                data['occupancy_sha256']=fingerprint
                assert data['rog_probability_buffer_bytes']==0,'ROG must not be initialized'
                assert data['free_voxels']==len(snapshot.occupied)-sum(snapshot.occupied)
                assert data['coverage_basis']=='free_space'
                free_volume=data['free_voxels']*snapshot.resolution**3
                assert abs(data['free_volume_m3']-free_volume)<1e-8
                assert data['total_voxels']==len(snapshot.occupied)
                assert data['blocked_voxels']==sum(snapshot.occupied)
                ratio=data['covered_free_volume_lower_bound_m3']/free_volume if free_volume else 0
                assert abs(ratio-data['free_space_coverage_lower_bound'])<1e-10
                assert data['coverage_lower_bound']==data['free_space_coverage_lower_bound']
                assert data['grid_size']==list(snapshot.size)
                assert data['memory_ratio']<=.5,'Geometry exceeds configured budget'
                data['targets_met']=data['status']=='target_reached'
                assert (code==0)==data['targets_met']
                if data['targets_met']:assert data['free_space_coverage_lower_bound']>=.8-1e-12
                rows.append(data);save_summary()
                print(f"{scene:10s} map={map_seed} {strategy:21s} free_cov={data['free_space_coverage_lower_bound']:.4f} mem={data['memory_ratio']:.4f} regions={data['regions']:3d} attempts={data['attempts']:4d} draws={data['seed_draws']:5d} sec={data['extraction_seconds']:.3f} {data['status']}",flush=True)
            stop(generator)
    print(f'PIPELINE PASS; targets met in {sum(r["targets_met"] for r in rows)}/{len(rows)} configurations',flush=True)
finally:
    save_summary()
    for proc in reversed(procs):stop(proc)
    for log in logs:log.close()
