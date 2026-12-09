#!/usr/bin/env python3
"""Prescribed collision-checked motion for mapping benchmarks (no planner under test)."""
import json,math
import numpy as np
import rospy
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import String
rospy.init_node('test_motion')
points=np.array(json.load(open(rospy.get_param('~path')))['points']);delta=np.diff(points,axis=0);lengths=np.linalg.norm(delta,axis=1);cumulative=np.r_[0,np.cumsum(lengths)]
speed=float(rospy.get_param('~speed',1));warmup=float(rospy.get_param('~warmup',5));duration=float(rospy.get_param('~duration',45))
pub=rospy.Publisher('/audit/pos_cmd',PositionCommand,queue_size=1);status=rospy.Publisher('~status',String,queue_size=1,latch=True)
from sensor_msgs.msg import PointCloud2
rospy.wait_for_message('/cloud_registered',PointCloud2,timeout=90)
rospy.sleep(2);start=rospy.Time.now().to_sec();rate=rospy.Rate(100)
while not rospy.is_shutdown():
 t=rospy.Time.now().to_sec()-start;travel=min(max(0,t-warmup),duration)*speed;distance=min(travel,cumulative[-1]-1e-8)
 idx=min(len(delta)-1,int(np.searchsorted(cumulative,distance,side='right')-1));fraction=(distance-cumulative[idx])/lengths[idx]
 p=points[idx]+fraction*delta[idx];v=delta[idx]/lengths[idx]*speed if warmup<t<warmup+duration and travel<cumulative[-1] else np.zeros(3)
 cmd=PositionCommand();cmd.header.stamp=rospy.Time.now();cmd.header.frame_id='world';cmd.trajectory_flag=cmd.TRAJECTORY_STATUS_READY
 cmd.position.x,cmd.position.y,cmd.position.z=p;cmd.velocity.x,cmd.velocity.y,cmd.velocity.z=v;cmd.yaw=0
 pub.publish(cmd)
 status.publish(String(data=json.dumps({'elapsed':t,'moving':bool(np.linalg.norm(v)>0),'distance':distance,'position':p.tolist(),'done':bool(t>=warmup+duration)})))
 rate.sleep()
