#!/usr/bin/env python3
"""Paired IID estimates for saved target-sweep covers; same free-space sample points."""
import ctypes as C,json,math
from pathlib import Path
import numpy as np
ws=Path(__file__).resolve().parents[3];out=ws/'results/coverage_audit'
base=json.loads((ws/'results/kr_4byte_sub2/mixed_map1_clearance_candidates_map.json').read_text());m=base['metrics']
occ=np.fromfile(ws/'results/kr_4byte_sub2/mixed_map1_occupancy.bin',dtype=np.uint8).reshape(m['grid_size'])
free=np.argwhere(occ==0);rng=np.random.default_rng(20261208);n=500000
points=np.ascontiguousarray(np.array(m['grid_origin'])+(free[rng.integers(0,len(free),n)]+rng.random((n,3)))*m['resolution'])
lib=C.CDLL(str(out/'audit_kernel.so'));lib.point_counts.argtypes=[C.c_void_p,C.c_int,C.c_void_p,C.c_void_p,C.c_int,C.c_void_p];lib.point_counts.restype=None
rows=[]
for target in (80,90,95):
 data=json.loads((out/'sweep'/f'target_{target}_map.json').read_text());metrics=data['metrics']
 assert metrics['grid_hash']==m['grid_hash']
 h=np.ascontiguousarray(np.concatenate([r['planes'] for r in data['regions']]),dtype=np.float64)
 offsets=np.array([0]+list(np.cumsum([len(r['planes']) for r in data['regions']])),dtype=np.int32)
 counts=np.zeros(n,dtype=np.int32)
 lib.point_counts(points.ctypes.data,n,h.ctypes.data,offsets.ctypes.data,len(offsets)-1,counts.ctypes.data)
 p=float(np.mean(counts>0));z=1.959963984540054
 mid=(p+z*z/(2*n))/(1+z*z/n);half=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
 row={'target':target/100,'regions':len(data['regions']),'certified_lower':metrics['free_space_coverage_lower_bound'],'sample_estimate':p,'wilson_95_ci':[mid-half,mid+half],'memory_ratio':metrics['memory_ratio'],'status':metrics['status'],'samples':n}
 rows.append(row);print(row,flush=True)
(out/'sweep_sampling.json').write_text(json.dumps(rows,indent=2))
