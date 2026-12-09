#!/usr/bin/env python3
"""Join extraction timing to source snapshots; summarize phase costs and plot live runs."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ws=Path(__file__).resolve().parents[3];root=ws/'results/marsim_online'
names=['bundled_7m_v1','bundled_7m_v2_rviz']
def rows(path):return [json.loads(s) for s in path.read_text().splitlines()]
summary=[]
fig,axes=plt.subplots(2,2,figsize=(12,7),sharex='col',layout='constrained')
for col,name in enumerate(names):
 d=root/name;maps={r['seq']:r for r in rows(d/'mapping.jsonl')};metrics={r['source_seq']:r for r in rows(d/'metrics.jsonl')}
 data=[r for r in rows(d/'extract.jsonl') if maps.get(r['seq'],{}).get('moving') and maps[r['seq']]['motion_elapsed']>=8]
 m=[metrics[r['seq']] for r in data];total=sum(r['extraction_seconds'] for r in m)
 phases={k:dict(mean_ms=1000*np.mean([r[k] for r in m]),share_core=sum(r[k] for r in m)/total) for k in ['sampling_seconds','firi_seconds','safety_repair_seconds','plane_prune_seconds','coverage_scan_seconds']}
 passed=sum(r['processing_ms']<100 and r['coverage']>=.8 and r['memory_ratio']<=.5 for r in data)
 result={'name':name,'samples':len(data),'joint_pass':passed,'joint_pass_fraction':passed/len(data),'phases':phases,'memory_ratio_min_max':[min(r['memory_ratio'] for r in data),max(r['memory_ratio'] for r in data)],'free_fraction_min_max':[min(r['free_voxels']/r['total_voxels'] for r in m),max(r['free_voxels']/r['total_voxels'] for r in m)],'roi_grid_bytes_min_max':[min(r['grid_baseline_bytes'] for r in m),max(r['grid_baseline_bytes'] for r in m)],'worst':max(data,key=lambda r:r['processing_ms'])}
 summary.append(result)
 t=[maps[r['seq']]['motion_elapsed']-5 for r in data]
 for field,label,color in [('processing_ms','Processing','#2166ac'),('core_ms','Core','#55a868')]:axes[0,col].plot(t,[r[field] for r in data],lw=1,label=label,color=color)
 axes[0,col].axhline(100,color='#b2182b',ls='--',label='100 ms');axes[0,col].set_title(name.replace('bundled_','').replace('_',' / '));axes[0,col].set_ylabel('Time (ms)');axes[0,col].legend()
 axes[1,col].plot(t,[100*r['coverage'] for r in data],color='#2166ac',lw=1,label='Free coverage lower bound')
 failed=[(tt,r) for tt,r in zip(t,data) if r['status']=='memory_budget'];axes[1,col].scatter([x[0] for x in failed],[100*x[1]['coverage'] for x in failed],s=6,color='#d95f02',label='Memory budget stop')
 axes[1,col].axhline(80,color='#b2182b',ls='--');axes[1,col].set_ylim(65,83);axes[1,col].set_ylabel('Free-space coverage (%)');axes[1,col].set_xlabel('Time since motion start (s)');axes[1,col].legend(loc='lower left')
 for row in range(2):axes[row,col].grid(alpha=.2)
(root/'analysis.json').write_text(json.dumps(summary,indent=2));fig.savefig(root/'online_performance.png',dpi=180)
print(json.dumps(summary,indent=2))
