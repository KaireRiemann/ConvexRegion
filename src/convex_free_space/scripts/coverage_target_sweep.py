#!/usr/bin/env python3
"""Re-extract one saved StaticGrid at different free-volume targets, without RViz."""
import argparse,json,os,signal,subprocess,time,xmlrpc.client
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--map',type=Path,required=True);p.add_argument('--occupancy',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
data=json.loads(a.map.read_text());m=data['metrics'];raw=a.occupancy.read_bytes()
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11379',ROS_HOSTNAME='127.0.0.1')
proxy=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
try:proxy.getPid('/coverage_sweep')
except OSError:pass
else:raise RuntimeError('Private master port is already in use')
procs=[];logs=[]
def start(cmd,name):
 log=open(a.output/(name+'.log'),'w');logs.append(log)
 proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT);procs.append(proc);return proc
try:
 start(['roscore','-p','11379'],'master')
 for _ in range(100):
  try:proxy.getPid('/coverage_sweep');break
  except OSError:time.sleep(.1)
 else:raise RuntimeError('Master did not start')
 import rospy
 from convex_free_space.msg import StaticGrid
 rospy.init_node('coverage_sweep',disable_signals=True)
 msg=StaticGrid();msg.header.frame_id=data['frame_id'];msg.header.stamp=rospy.Time.now();msg.resolution=m['resolution'];msg.size=m['grid_size']
 msg.origin.x,msg.origin.y,msg.origin.z=m['grid_origin'];msg.occupied=raw;msg.scene=m['scene'];msg.map_seed=m['map_seed'];msg.clearance=m['clearance']
 pub=rospy.Publisher('/audit/grid',StaticGrid,queue_size=1,latch=True);pub.publish(msg)
 rows=[]
 for target in [.8,.9,.95]:
  name=f'target_{int(100*target)}';prefix=a.output/name
  proc=start(['rosrun','convex_free_space','convex_cover_node','__name:=coverage_target',
   'environment_grid:=/audit/grid','_mode:=static','_exit_after_extract:=true','_output_prefix:='+str(prefix),
   '_seed_strategy:=clearance_candidates','_random_seed:=42','_seed_candidates:=16','_coverage_subdivisions:=2',
   '_max_regions:=2000','_max_attempts:=5000','_grid_bytes_per_voxel:=4','_max_memory_ratio:=0.5','_target_coverage:='+str(target)],name)
  code=proc.wait(timeout=180);assert code in (0,2),name
  result=json.loads(Path(str(prefix)+'_map.json').read_text());metrics=result['metrics']
  assert metrics['grid_hash']==m['grid_hash']
  if target==.8:assert result['regions']==data['regions'],'Baseline cover changed'
  rows.append(metrics);(a.output/'target_sweep.json').write_text(json.dumps(rows,indent=2))
  print({k:metrics[k] for k in ['target_coverage','status','regions','free_space_coverage_lower_bound','center_coverage','memory_ratio','extraction_seconds']},flush=True)
finally:
 for proc in reversed(procs):
  if proc.poll() is None:
   proc.send_signal(signal.SIGINT)
   try:proc.wait(timeout=15)
   except subprocess.TimeoutExpired:proc.kill();proc.wait()
 for log in logs:log.close()
