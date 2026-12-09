#!/usr/bin/env python3
"""Render actual RViz and verify environment regeneration replaces the full cover."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xmlrpc.client
import yaml
ws=Path(__file__).resolve().parents[3]
results=Path(os.environ.get('CONVEX_SMOKE_RESULTS',str(ws/'results/rviz_topics')));results.mkdir(parents=True,exist_ok=True)
port=int(os.environ.get('CONVEX_SMOKE_PORT','11378'))
os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}',ROS_HOSTNAME='127.0.0.1',DISPLAY=':88',LIBGL_ALWAYS_SOFTWARE='1')
proxy=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
try:proxy.getPid('/kr_smoke')
except OSError:pass
else:raise SystemExit('Private master port already in use')
procs=[];logs=[]
def start(cmd,name):
    log=open(results/(name+'.log'),'w');logs.append(log)
    proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT);procs.append(proc);return proc

def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=15)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
try:
    master=start(['roscore','-p',str(port)],'master')
    for _ in range(100):
        try:proxy.getPid('/kr_smoke');break
        except OSError:time.sleep(.1)
    else:raise RuntimeError('Master startup timeout')
    xvfb=start(['Xvfb',':88','-screen','0','1400x900x24','-nolisten','tcp'],'xvfb')
    time.sleep(1)
    if xvfb.poll() is not None:raise RuntimeError('Xvfb startup failed')
    import rospy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import MarkerArray
    from PIL import ImageGrab
    rospy.init_node('kr_smoke',disable_signals=True)
    updates=[]
    sub=rospy.Subscriber('/convex_cover/metrics',String,lambda m:updates.append(json.loads(m.data)))
    # Saved desktop coordinates may lie outside the test's 1400x900 Xvfb.
    # Normalize only the test copy; preserve the user's actual RViz configuration.
    view=yaml.safe_load((ws/'src/convex_free_space/rviz/cover.rviz').read_text())
    view['Window Geometry'].update(X=0,Y=0,Width=1400,Height=900)
    test_view=results/'test_view.rviz';test_view.write_text(yaml.safe_dump(view,sort_keys=False))
    launch=start(['roslaunch','convex_free_space','demo.launch','scene:=mixed','seed_strategy:=clearance_candidates',
                  'rviz_config:='+str(test_view),'output_prefix:='+str(results/'demo')],'launch')
    for _ in range(300):
        if any(m.get('status')=='target_reached' for m in updates):break
        if launch.poll() is not None:raise RuntimeError('Launch exited')
        time.sleep(.1)
    else:raise RuntimeError('Initial cover did not reach target')
    first=updates[-1]
    marker=rospy.wait_for_message('/convex_cover/markers',MarkerArray,timeout=20)
    assert any(m.ns=='seeds' and len(m.points)==first['regions'] for m in marker.markers)
    occupancy=rospy.wait_for_message('/convex_cover/viz/occupancy',MarkerArray,timeout=10)
    surfaces=rospy.wait_for_message('/convex_cover/viz/regions',MarkerArray,timeout=10)
    cubes=[m for m in occupancy.markers if m.action==m.ADD]
    faces=[m for m in surfaces.markers if m.action==m.ADD]
    assert cubes and all(m.type==m.CUBE_LIST and len(m.colors)==len(m.points) for m in cubes)
    assert len(faces)==first['regions'] and all(m.type==m.TRIANGLE_LIST for m in faces)
    assert len({(m.color.r,m.color.g,m.color.b,m.color.a) for m in faces})==1
    assert len({(c.r,c.g,c.b) for c in cubes[0].colors})>5
    time.sleep(5)
    ImageGrab.grab(xdisplay=':88').save(results/'mixed.png')
    print('MIXED COVER + SEPARATE VISUAL LAYERS + RVIZ PASS',first,flush=True)
    params=yaml.safe_load((ws/'src/convex_free_space/config/scenes/forest.yaml').read_text())
    rospy.set_param('/environment/params',params['params'])
    rospy.set_param('/environment/scene','forest');rospy.set_param('/environment/map_seed',7)
    rospy.wait_for_service('/environment/regenerate',timeout=5)
    assert rospy.ServiceProxy('/environment/regenerate',Trigger)().success
    for _ in range(300):
        if any(m.get('scene')=='forest' and m.get('status')=='target_reached' for m in updates):break
        time.sleep(.1)
    else:raise RuntimeError('Regenerated map was not extracted')
    last=updates[-1]
    assert last['grid_hash']!=first['grid_hash'] and last['map_seed']==7
    reference=ws/'results/kr_4byte_sub2/forest_map7_clearance_candidates_map.json'
    if reference.exists():
        expected=json.loads(reference.read_text())
        actual=json.loads((results/'demo_map.json').read_text())
        assert actual['regions']==expected['regions'],'In-process regeneration changed deterministic halfspaces'

    assert any(m['status']=='invalidated_by_map_update' for m in updates)
    time.sleep(3)
    ImageGrab.grab(xdisplay=':88').save(results/'forest.png')
    names=proxy.getSystemState('/kr_smoke')[2]
    assert any('/convex_cover_rviz' in nodes for topic,nodes in names[1] if topic=='/convex_cover/viz/occupancy')
    assert any('/convex_cover_rviz' in nodes for topic,nodes in names[1] if topic=='/convex_cover/viz/regions')
    print('FOREST REGENERATION + INVALIDATION + FULL REEXTRACTION PASS',last,flush=True)
    rospy.set_param('/environment/clearance',0.2)
    assert rospy.ServiceProxy('/environment/regenerate',Trigger)().success
    for _ in range(300):
        if any(m.get('clearance')==0.2 and m.get('status')=='target_reached' for m in updates):break
        time.sleep(.1)
    else:raise RuntimeError('Static obstacle inflation case did not reach target')
    inflated=updates[-1]
    assert inflated['free_voxels']<last['free_voxels'] and inflated['grid_hash']!=last['grid_hash']
    print('STATIC CLEARANCE 0.2m PASS',inflated,flush=True)
    from check_rviz_camera import check_camera
    check_camera(results)
    (results/'smoke_metrics.json').write_text(json.dumps([first,last,inflated],indent=2))
finally:
    for proc in reversed(procs):stop(proc)
    for log in logs:log.close()
