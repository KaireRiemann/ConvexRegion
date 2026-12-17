#!/usr/bin/env python3
"""Isolated live MARSIM/ROG benchmark; records every completed snapshot extraction."""
import argparse,json,os,signal,subprocess,time,xmlrpc.client,threading
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--name',default='run_'+time.strftime('%Y%m%d_%H%M%S'));p.add_argument('--duration',type=float,default=45);p.add_argument('--speed',type=float,default=1);p.add_argument('--map-config');p.add_argument('--target',type=float,default=.8);p.add_argument('--render',action='store_true')
p.add_argument('--sim-config');p.add_argument('--path');p.add_argument('--rviz-config')
p.add_argument('--record-snapshots',action='store_true');reuse_mode=p.add_mutually_exclusive_group();reuse_mode.add_argument('--cold',action='store_true');reuse_mode.add_argument('--reuse',action='store_true')
a=p.parse_args();ws=Path(__file__).resolve().parents[3];out=ws/'results/marsim_online'/a.name;out.mkdir(parents=True,exist_ok=True)
if a.speed<=0 or a.duration<=0 or not 0<a.target<=1:p.error('speed/duration must be positive and target must be in (0,1]')
if (out/'extract.jsonl').exists():raise RuntimeError('Results already exist; choose another --name')
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11383',ROS_HOSTNAME='127.0.0.1',DISPLAY=':0',DISABLE_ROS1_EOL_WARNINGS='1')
proxy=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
try:proxy.getPid('/online_test')
except OSError:pass
else:raise RuntimeError('Private master 11383 already in use')
snapshot_bag=None;snapshot_count=0;snapshot_seqs=[];snapshot_lock=threading.Lock();subs=[];procs=[];logs=[];extract=[];maps=[];metrics=[];positions=[];scans=[];motion={};errors=[];latest_region_map={}
streams={k:open(out/(k+'.jsonl'),'w') for k in ['extract','mapping','metrics']}
def start(cmd,name):
 log=open(out/(name+'.log'),'w');logs.append(log);proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT);procs.append(proc);return proc

def stats(values):
 v=np.asarray(values,dtype=float)
 return {k:float(x) for k,x in zip(['min','mean','p50','p95','p99','max'],[v.min(),v.mean(),*np.percentile(v,[50,95,99]),v.max()])} if len(v) else {}
try:
 start(['roscore','-p','11383'],'master')
 for _ in range(100):
  try:proxy.getPid('/online_test');break
  except OSError:time.sleep(.1)
 import rospy
 from std_msgs.msg import String
 from convex_free_space.msg import StaticGrid
 if a.record_snapshots:
  import rosbag
  snapshot_bag=rosbag.Bag(str(out/'snapshots.bag'),'w')
 from nav_msgs.msg import Odometry
 from sensor_msgs.msg import PointCloud2
 rospy.init_node('online_test',disable_signals=True)
 def record(msg,key,rows):
  d=json.loads(msg.data)
  if 'invalidated' in d.get('status',''):return
  d['received_wall']=time.time();d['motion_elapsed']=motion.get('elapsed',-1);d['moving']=motion.get('moving',False)
  rows.append(d);streams[key].write(json.dumps(d)+'\n');streams[key].flush()
 def snapshot(msg):
  global snapshot_count
  with snapshot_lock:
   if snapshot_bag is not None:
    snapshot_bag.write('/rog_local/grid',msg,t=msg.header.stamp);snapshot_count+=1;snapshot_seqs.append(msg.header.seq)
 def region_map(msg):
  global latest_region_map
  data=json.loads(msg.data)
  if 'regions' in data:latest_region_map=data
 def movement(msg):motion.update(json.loads(msg.data))
 def odom(msg):
  if not positions or msg.header.stamp.to_sec()-positions[-1][0]>.1:
   q=msg.pose.pose.position;positions.append([msg.header.stamp.to_sec(),q.x,q.y,q.z])
 subs=[rospy.Subscriber('/convex_cover/timing',String,lambda m:record(m,'extract',extract),queue_size=100),rospy.Subscriber('/rog_local/timing',String,lambda m:record(m,'mapping',maps),queue_size=100),rospy.Subscriber('/convex_cover/metrics',String,lambda m:record(m,'metrics',metrics),queue_size=100),rospy.Subscriber('/test_motion/status',String,movement,queue_size=1),rospy.Subscriber('/lidar_slam/odom',Odometry,odom,queue_size=20),rospy.Subscriber('/cloud_registered',PointCloud2,lambda m:scans.append([m.header.stamp.to_sec(),m.width*m.height]),queue_size=10)]
 if a.render:subs.append(rospy.Subscriber('/convex_cover/map',String,region_map,queue_size=1))
 if snapshot_bag is not None:subs.append(rospy.Subscriber('/rog_local/grid',StaticGrid,snapshot,queue_size=1000))
 cmd=['roslaunch','convex_free_space','marsim_online.launch','rviz:=false','speed:='+str(a.speed),'duration:='+str(a.duration),'target_coverage:='+str(a.target),'reuse_regions:='+('true' if a.reuse else 'false')]
 if a.map_config:cmd+=['map_config:='+a.map_config]
 if a.sim_config:cmd+=['sim_config:='+a.sim_config]
 if a.path:cmd+=['path:='+a.path]
 launch=start(cmd,'launch');beg=time.time();last=beg;captured=False;next_capture=15
 if a.render:
  xvfb=start(['Xvfb',':88','-screen','0','1400x900x24','-nolisten','tcp'],'xvfb');time.sleep(1)
  assert xvfb.poll() is None,'Private Xvfb failed'
  start(['env','DISPLAY=:88','LIBGL_ALWAYS_SOFTWARE=1','rviz','-d',str(a.rviz_config or ws/'src/convex_free_space/rviz/online.rviz'),'__name:=online_test_rviz'],'rviz')
 while time.time()-beg<a.duration+100:
  if launch.poll() is not None:raise RuntimeError('Simulation launch exited; inspect launch.log')
  if a.render and motion.get('elapsed',0)>next_capture and extract:
   from PIL import ImageGrab
   picture=ImageGrab.grab(xdisplay=':88');picture.save(out/f'online_{next_capture:03d}.png')
   if not captured:picture.save(out/'online.png')
   if latest_region_map:(out/f'online_{next_capture:03d}_map.json').write_text(json.dumps(latest_region_map)+'\n')
   captured=True;next_capture+=15
  if motion.get('done'):break
  if time.time()-last>10:
   print(f"{a.name}: clouds={len(scans)} maps={len(maps)} covers={len(extract)} motion={motion.get('elapsed',-1):.1f} last_core_ms={extract[-1]['core_ms'] if extract else -1:.1f}",flush=True);last=time.time()
  time.sleep(.2)
 else:raise RuntimeError('Simulation/motion timeout')
 # Allow only a short drain; explicitly report an uncompleted/in-flight backlog.
 time.sleep(2)
finally:
 for proc in reversed(procs):
  if proc.poll() is None:
   proc.send_signal(signal.SIGINT)
   try:proc.wait(timeout=15)
   except subprocess.TimeoutExpired:proc.kill();proc.wait()
 if snapshot_bag is not None:
  # Stop callbacks before closing the bag; launch has already drained and exited.
  for sub in subs:sub.unregister()
  with snapshot_lock:
   snapshot_bag.close();snapshot_bag=None
 for log in logs:log.close()
 for f in streams.values():f.close()
 np.savetxt(out/'odometry.csv',np.array(positions),delimiter=',',header='stamp,x,y,z')
 by_seq={x['seq']:x for x in maps}
 steady=[x for x in extract if by_seq.get(x['seq'],{}).get('moving') and by_seq[x['seq']]['motion_elapsed']>=8]
 successful=[x for x in steady if x['status']=='target_reached']
 for row in maps:
  lo=np.array(row['snapshot_min']);hi=np.array(row['snapshot_max']);vlow=np.array(row['visualization_min']);vhigh=np.array(row['visualization_max'])
  if np.any(lo<vlow-1e-6) or np.any(hi>vhigh+1e-6):errors.append('Snapshot exceeds visualization bounds')
 summary={'name':a.name,'sim_config':a.sim_config,'path':a.path,'recorded_snapshots':snapshot_count,'snapshot_recording_complete':(snapshot_seqs==[r['seq'] for r in maps]) if a.record_snapshots else None,'reuse_regions':a.reuse,'rviz_rendered':a.render and captured,'speed_mps':a.speed,'duration_s':a.duration,'clouds':len(scans),'map_snapshots':len(maps),'completed_extractions':len(extract),'moving_extractions':len(steady),'moving_selection':'source snapshot moving and motion_elapsed>=8s','all_statuses':{s:sum(x['status']==s for x in extract) for s in set(x['status'] for x in extract)},'all_processing_ms':stats([x['processing_ms'] for x in extract]),'target_reached':len(successful),'statuses':{s:sum(x['status']==s for x in steady) for s in set(x['status'] for x in steady)},'core_ms':stats([x['core_ms'] for x in steady]),'processing_ms':stats([x['processing_ms'] for x in steady]),'source_to_output_ms':stats([x['source_to_output_ms'] for x in steady]),'core_under_100ms':sum(x['core_ms']<100 for x in steady),'processing_under_100ms':sum(x['processing_ms']<100 for x in steady),'coverage':stats([x['coverage'] for x in steady]),'regions':stats([x['regions'] for x in steady]),'mapping_ms':stats([x['map_update_ms'] for x in maps]),'roi_bounds_errors':errors,'source_seq_gaps':sum(max(0,b['seq']-c['seq']-1) for c,b in zip(extract[:-1],extract[1:])),'last_snapshot_seq':maps[-1]['seq'] if maps else 0,'last_completed_seq':extract[-1]['seq'] if extract else 0,'odom_span_m':np.ptp(np.array(positions)[:,1:4],axis=0).tolist() if positions else [],'trajectory_done':motion.get('done',False),'all_moving_frames_under_100ms_and_target':bool(steady) and len(successful)==len(steady) and all(x['processing_ms']<100 for x in steady)}
 (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2),flush=True)
