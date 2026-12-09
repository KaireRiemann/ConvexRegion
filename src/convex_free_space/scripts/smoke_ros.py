#!/usr/bin/env python3
"""Live cloud/odometry + extraction/invalidation integration test and RViz render."""
import json
import os
from pathlib import Path
import subprocess
import signal
import time
import xmlrpc.client

ws=Path(__file__).resolve().parents[3]
results=ws/'results'
port=int(os.environ.get('CONVEX_SMOKE_PORT','11378'))
os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}',ROS_HOSTNAME='127.0.0.1',DISPLAY=':88',LIBGL_ALWAYS_SOFTWARE='1')
proxy=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
try:
    proxy.getPid('/convex_smoke')
except OSError:
    pass
else:
    raise SystemExit('Smoke test ROS port already in use')
procs=[]
logs=[]
def start(cmd, name):
    log=open(results/(name+'.log'),'w'); logs.append(log)
    proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT); procs.append(proc)
    return proc

def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try: proc.wait(timeout=15)
        except subprocess.TimeoutExpired: proc.kill(); proc.wait()

try:
    master=start(['roscore','-p',str(port)],'smoke_master')
    for _ in range(100):
        try: proxy.getPid('/convex_smoke'); break
        except OSError: time.sleep(.1)
    else: raise RuntimeError('Master startup timeout')
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2,PointField
    from sensor_msgs import point_cloud2
    from std_msgs.msg import Header,String
    from std_srvs.srv import Trigger
    rospy.init_node('convex_smoke',disable_signals=True)
    node=start([str(ws/'devel/lib/convex_free_space/convex_cover_rog_node'),
        '_mode:=live','_map_config:='+str(ws/'src/convex_free_space/config/rog_map.yaml'),
        '_output_prefix:='+str(results/'live_smoke')],'live_smoke')
    rospy.wait_for_service('/convex_cover/extract',timeout=30)
    odom_pub=rospy.Publisher('/odom',Odometry,queue_size=1)
    cloud_pub=rospy.Publisher('/cloud',PointCloud2,queue_size=1)
    for _ in range(100):
        if odom_pub.get_num_connections() and cloud_pub.get_num_connections(): break
        time.sleep(.1)
    else: raise RuntimeError('Cloud/odom not connected')
    points=[]
    xs=[-5.8+.2*i for i in range(59)]
    ys=[-4.8+.2*i for i in range(49)]
    zs=[.1+.2*i for i in range(20)]
    for x in xs:
        for y in ys:
            points.extend([(x,y,.1,1.),(x,y,3.9,1.)])
    for x in xs:
        for z in zs:
            points.extend([(x,-4.8,z,1.),(x,4.8,z,1.)])
    for y in ys:
        for z in zs:
            points.extend([(-5.8,y,z,1.),(5.8,y,z,1.)])
    fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(['x','y','z','intensity'])]
    def publish_frame():
        stamp=rospy.Time.now()
        odom=Odometry(); odom.header=Header(stamp=stamp,frame_id='world'); odom.pose.pose.position.z=2
        odom.pose.pose.orientation.w=1; odom_pub.publish(odom)
        time.sleep(.05)
        cloud_pub.publish(point_cloud2.create_cloud(Header(stamp=stamp,frame_id='world'),fields,points))
    for _ in range(3): publish_frame(); time.sleep(.3)
    response=rospy.ServiceProxy('/convex_cover/extract',Trigger)()
    metric=json.loads(rospy.wait_for_message('/convex_cover/metrics',String,timeout=10).data)
    assert response.success and metric['coverage_lower_bound']>=.8 and metric['memory_ratio']<=.5, metric
    print('LIVE EXTRACTION PASS',metric,flush=True)
    updates=[]
    sub=rospy.Subscriber('/convex_cover/metrics',String,lambda m: updates.append(json.loads(m.data)))
    publish_frame()
    for _ in range(100):
        if any(m['status']=='invalidated_by_map_update' for m in updates): break
        time.sleep(.1)
    else: raise RuntimeError('Live cover was not invalidated after update')
    print('LIVE INVALIDATION PASS',flush=True)
    sub.unregister(); stop(node)
    xvfb=start(['Xvfb',':88','-screen','0','1400x900x24','-nolisten','tcp'],'xvfb')
    time.sleep(1)
    if xvfb.poll() is not None: raise RuntimeError('Xvfb failed, display may be occupied')
    demo=start(['roslaunch','convex_free_space','rog_demo.launch','scene:=pillars',
                'output_prefix:='+str(results/'rviz_demo')],'rviz_demo')
    deadline=time.time()+40
    while time.time()<deadline:
        if demo.poll() is not None: raise RuntimeError('Demo exited early')
        if (results/'rviz_demo_metrics.json').exists(): break
        time.sleep(.2)
    else: raise RuntimeError('Demo did not publish metrics')
    # Wait for RViz/Ogre to connect and render the latched markers.
    time.sleep(8)
    from PIL import ImageGrab
    ImageGrab.grab(xdisplay=':88').save(results/'rviz_pillars.png')
    names=proxy.getSystemState('/convex_smoke')[2]
    assert any('/convex_cover_rviz' in subscribers for topic,subscribers in names[1] if topic=='/convex_cover/markers'), names
    print('RVIZ CONNECTED, screenshot:',results/'rviz_pillars.png',flush=True)
finally:
    for proc in reversed(procs): stop(proc)
    for log in logs: log.close()
