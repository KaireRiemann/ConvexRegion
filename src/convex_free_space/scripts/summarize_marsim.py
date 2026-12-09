#!/usr/bin/env python3
"""Recompute source-time-aligned benchmark statistics from raw JSONL records."""
from pathlib import Path
import json
import numpy as np
ws=Path(__file__).resolve().parents[3];root=ws/'results/marsim_online'
def stats(values):
 v=np.asarray(values,dtype=float)
 return dict(zip(['min','mean','p50','p95','p99','max'],map(float,[v.min(),v.mean(),*np.percentile(v,[50,95,99]),v.max()]))) if len(v) else {}
for folder in root.glob('knownfree_*'):
 if not folder.is_dir() or not (folder/'summary.json').exists():continue
 s=json.loads((folder/'summary.json').read_text());e=[json.loads(x) for x in (folder/'extract.jsonl').read_text().splitlines()];m=[json.loads(x) for x in (folder/'mapping.jsonl').read_text().splitlines()];by_seq={x['seq']:x for x in m}
 steady=[x for x in e if by_seq.get(x['seq'],{}).get('moving') and by_seq[x['seq']]['motion_elapsed']>=8]
 s.update(moving_extractions=len(steady),moving_selection='source snapshot moving and motion_elapsed>=8s',target_reached=sum(x['status']=='target_reached' for x in steady),statuses={v:sum(x['status']==v for x in steady) for v in set(x['status'] for x in steady)},all_statuses={v:sum(x['status']==v for x in e) for v in set(x['status'] for x in e)},all_processing_ms=stats([x['processing_ms'] for x in e]))
 for key in ['core_ms','processing_ms','source_to_output_ms','coverage','regions']:s[key]=stats([x[key] for x in steady])
 s['core_under_100ms']=sum(x['core_ms']<100 for x in steady);s['processing_under_100ms']=sum(x['processing_ms']<100 for x in steady)
 s['all_moving_frames_under_100ms_and_target']=bool(steady) and all(x['processing_ms']<100 and x['status']=='target_reached' for x in steady)
 (folder/'summary.json').write_text(json.dumps(s,indent=2))
 print(folder.name,len(steady),s['core_ms'],s['statuses'])
