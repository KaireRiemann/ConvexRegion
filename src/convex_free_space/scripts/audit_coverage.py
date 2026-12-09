#!/usr/bin/env python3
"""Audit a fixed exported cover against its exact saved occupancy mask."""
import argparse, ctypes as C, json, math, subprocess
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from scipy.ndimage import binary_dilation

parser=argparse.ArgumentParser()
parser.add_argument('--map',type=Path,required=True)
parser.add_argument('--occupancy',type=Path,required=True)
parser.add_argument('--output',type=Path,required=True)
parser.add_argument('--samples',type=int,default=500000)
parser.add_argument('--depth',type=int,default=4)
a=parser.parse_args();a.output.mkdir(parents=True,exist_ok=True)
data=json.loads(a.map.read_text());m=data['metrics'];size=tuple(m['grid_size']);origin=np.array(m['grid_origin']);res=m['resolution']
occ=np.fromfile(a.occupancy,dtype=np.uint8).reshape(size)
assert np.isin(occ,[0,1]).all()
# Match the snapshot by hash, not just by dimensions/free count.
hash_value=14695981039346656037
for v in occ.flat:hash_value=((hash_value^int(v))*1099511628211)&((1<<64)-1)
assert f'{hash_value:x}'==m['grid_hash']
free=np.argwhere(occ==0);centers=np.ascontiguousarray(origin+(free+.5)*res)
assert len(free)==m['free_voxels']
planes=np.ascontiguousarray(np.concatenate([r['planes'] for r in data['regions']]),dtype=np.float64)
offsets=np.array([0]+list(np.cumsum([len(r['planes']) for r in data['regions']])),dtype=np.int32)
libpath=a.output/'audit_kernel.so'
subprocess.run(['g++','-O3','-std=c++17','-shared','-fPIC',str(Path(__file__).with_name('coverage_audit_kernel.cpp')),'-o',str(libpath)],check=True)
lib=C.CDLL(str(libpath.resolve()));ptr=C.c_void_p
lib.point_counts.argtypes=[ptr,C.c_int,ptr,ptr,C.c_int,ptr];lib.point_counts.restype=None
lib.volume_bounds.argtypes=[ptr,C.c_int,ptr,ptr,C.c_int,C.c_double,C.c_int,ptr,ptr];lib.volume_bounds.restype=None

def evaluate(points):
 points=np.ascontiguousarray(points,dtype=np.float64);out=np.zeros(len(points),dtype=np.int32)
 lib.point_counts(points.ctypes.data,len(points),planes.ctypes.data,offsets.ctypes.data,len(offsets)-1,out.ctypes.data)
 return out

counts=evaluate(centers);covered=counts>0
assert abs(covered.mean()-m['center_coverage'])<1e-10
report={'map':str(a.map),'grid_hash':m['grid_hash'],'regions':len(data['regions']),'free_volume_m3':len(free)*res**3,'reported_lower_bound':m['coverage_lower_bound'],'free_center_coverage':float(covered.mean())}
lo=np.zeros(a.depth+1);hi=np.zeros(a.depth+1)
lib.volume_bounds(centers.ctypes.data,len(centers),planes.ctypes.data,offsets.ctypes.data,len(offsets)-1,res/2,a.depth,lo.ctypes.data,hi.ctypes.data)
lo/=len(free);hi/=len(free)
assert abs(lo[1]-m['coverage_lower_bound'])<1e-10
report['fixed_geometry_bounds']=[{'subdivisions':2**i,'subcell_size_m':res/(2**i),'lower':float(lo[i]),'upper':float(hi[i])} for i in range(a.depth+1)]
print('BOUNDS',report['fixed_geometry_bounds'],flush=True)
# IID uniform sampling conditioned on free: equal-volume free cells, then uniform offsets.
rng=np.random.default_rng(20261208)
points=origin+(free[rng.integers(0,len(free),a.samples)]+rng.random((a.samples,3)))*res
sample_counts=evaluate(points);p=float(np.mean(sample_counts>0));n=a.samples;z=1.959963984540054
mid=(p+z*z/(2*n))/(1+z*z/n);half=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
report['monte_carlo']={'samples':n,'seed':20261208,'estimate':p,'wilson_95_ci':[mid-half,mid+half],'uncovered_free_volume_estimate_m3':(1-p)*len(free)*res**3}
report['overlap']={'mean_regions_per_covered_sample':float(sample_counts[sample_counts>0].mean()),'p95_regions_per_covered_sample':float(np.quantile(sample_counts[sample_counts>0],.95)),'max_regions_per_sample':int(sample_counts.max())}
mask=np.zeros(size,dtype=bool);mask[tuple(free.T)]=covered
report['xy_projection_center_coverage']=float(mask.any(axis=2).sum()/(occ==0).any(axis=2).sum())
report['coverage_by_z']=[{'z_m':origin[2]+(k+.5)*res,'free_cells':int((occ[:,:,k]==0).sum()),'center_coverage':float(mask[:,:,k].sum()/(occ[:,:,k]==0).sum())} for k in range(size[2]) if (occ[:,:,k]==0).any()]
near=binary_dilation(occ.astype(bool),structure=np.ones((3,3,3))) & (occ==0)
edge=np.zeros(size,bool);edge[[0,-1],:,:]=True;edge[:,[0,-1],:]=True;edge[:,:,[0,-1]]=True
missing=(occ==0)&~mask
report['uncovered_centers']={'count':int(missing.sum()),'in_outermost_cell_layer':int((missing&edge).sum()),'adjacent_to_obstacle_26_neighbors':int((missing&near).sum()),'neither_boundary_nor_obstacle_neighbor':int((missing&~edge&~near).sum())}
(a.output/'audit.json').write_text(json.dumps(report,indent=2))
# Three horizontal sections expose voids hidden by translucent surface projection.
fig,axes=plt.subplots(1,3,figsize=(14,4.8),layout='constrained')
colors=ListedColormap(['#e6effb','#fb8c4c','#35404c'])
for ax,height in zip(axes,[.5,2.5,4.5]):
 k=min(size[2]-1,max(0,int(round((height-origin[2])/res-.5))))
 layer=np.where(occ[:,:,k],2,np.where(mask[:,:,k],0,1))
 ax.imshow(layer.T,origin='lower',cmap=colors,vmin=0,vmax=2,extent=[origin[0],origin[0]+size[0]*res,origin[1],origin[1]+size[1]*res],interpolation='nearest')
 ax.set_title(f"z = {origin[2]+(k+.5)*res:.1f} m | free centers covered: {report['coverage_by_z'][k]['center_coverage']:.1%}")
 ax.set_xlabel('x (m)');ax.set_ylabel('y (m)')
from matplotlib.patches import Patch
fig.legend(handles=[Patch(color=colors(i),label=t) for i,t in enumerate(['Covered free center','Uncovered free center','Occupied voxel'])],loc='lower center',bbox_to_anchor=(.5,-.06),ncol=3)
fig.suptitle(f'Fixed {len(data["regions"])}-region cover: horizontal sections (center classification, not exact area)')
fig.savefig(a.output/'slices.png',dpi=170,bbox_inches='tight');plt.close(fig)
fig,ax=plt.subplots(figsize=(8,4),layout='constrained')
ax.fill_between([res/2**i for i in range(a.depth+1)],100*lo,100*hi,color='#d5e5fa',label='Certified enclosure (fixed geometry)')
ax.plot([res/2**i for i in range(a.depth+1)],100*lo,'o-',color='#28599b',label='Certified lower bound')
ax.axhline(p*100,color='#dd7836',label=f'Monte Carlo: {p:.2%}')
target=100*m.get('target_coverage',.8)
ax.axhline(target,ls='--',color='gray',label=f'Extraction target: {target:g}%')
ax.set_xscale('log',base=2);ax.set_xticks([res/2**i for i in range(a.depth+1)], [f'{res/2**i:g}' for i in range(a.depth+1)]);ax.invert_xaxis();ax.set_xlabel('Audit subcell size (m), finer →');ax.set_ylabel('Free-space coverage (%)');ax.legend(fontsize=8)
fig.savefig(a.output/'bounds.png',dpi=170);plt.close(fig)
print(json.dumps(report,indent=2),flush=True)
