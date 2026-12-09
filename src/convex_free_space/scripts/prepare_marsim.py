#!/usr/bin/env python3
"""Prepare a collision-checked prescribed path and MARSIM config from generated kr occupancy."""
from pathlib import Path
import heapq,json,os
import numpy as np
from scipy.ndimage import binary_dilation
import yaml
ws=Path(__file__).resolve().parents[3];pkg=ws/'src/convex_free_space'
cfg=yaml.safe_load((pkg/'config/scenes/large_forest.yaml').read_text());r=cfg['map']['resolution'];origin=np.array(cfg['map']['origin']);size=np.rint(np.array(cfg['map']['size'])/r).astype(int)
occ=np.fromfile(ws/'src/marsim/perfect_drone_sim/pcd/large_forest_occupancy.bin',dtype=np.uint8).reshape(size)
z=2.0;zlo=int((z-.35-origin[2])/r);zhi=int((z+.35-origin[2])/r)+1
blocked=binary_dilation(occ[:,:,zlo:zhi].any(axis=2),iterations=2)
free=np.argwhere(~blocked)
def nearest(xy):
 p=(np.array(xy)-origin[:2])/r-.5
 return tuple(free[np.argmin(((free-p)**2).sum(axis=1))])
def astar(start,goal):
 heap=[(0,start)];cost={start:0};parent={}
 while heap:
  _,u=heapq.heappop(heap)
  if u==goal:
   out=[u]
   while u!=start:u=parent[u];out.append(u)
   return out[::-1]
  for dx,dy in [(1,0),(-1,0),(0,1),(0,-1)]:
   v=(u[0]+dx,u[1]+dy)
   if not (0<=v[0]<size[0] and 0<=v[1]<size[1]) or blocked[v]:continue
   d=cost[u]+1
   if d<cost.get(v,1e20):cost[v]=d;parent[v]=u;heapq.heappush(heap,(d+abs(v[0]-goal[0])+abs(v[1]-goal[1]),v))
 raise RuntimeError('No free test path')
anchors=[nearest(x) for x in [(-18,-18),(18,-18),(18,18),(-18,18),(-18,-18)]]
route=[]
for a,b in zip(anchors[:-1],anchors[1:]):route+=astar(a,b)[:-1]
route.append(anchors[-1]);points=[[origin[0]+(x+.5)*r,origin[1]+(y+.5)*r,z] for x,y in route]
length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum());(ws/'maps/flight_path.json').write_text(json.dumps({'points':points,'length_m':length,'z_clearance_band_m':.35,'xy_dilation_steps':2,'xy_dilation_connectivity':4,'map_seed':7}))
sim={'pcd_name':'large_forest_environment.pcd','mesh_resource':'package://perfect_drone_sim/meshes/yunque-M.dae','cmd_topic':'/audit/pos_cmd','odom_topic':'/lidar_slam/odom','pose_topic':'/lidar_slam/pose','local_pc_topic':'/cloud_registered','global_pc_topic':'/global_pc','robot_frame_id':'perfect_drone','init_position':dict(zip(['x','y','z'],map(float,points[0]))),'init_yaw':0.0,'is_360lidar':True,'polar_resolution':0.4,'downsample_res':0.1,'vertical_fov':178.0,'sensing_blind':0.1,'sensing_horizon':24.0,'sensing_rate':10,'print_time_consumption':False,'lidar_type':2,'depth_image_en':False}
(pkg/'config/marsim_large.yaml').write_text(yaml.safe_dump(sim,sort_keys=False))
print({'size_m':cfg['map']['size'],'occupied_points':int(occ.sum()),'path_length_m':length,'initial_position':points[0]})
