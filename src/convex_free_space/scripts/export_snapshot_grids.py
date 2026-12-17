#!/usr/bin/env python3
"""Export the exact bag snapshots referenced by saved online_*_map.json visualizations."""
import argparse
import json
from pathlib import Path
import numpy as np
import rosbag

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('run', type=Path)
args = parser.parse_args()
wanted = {json.loads(path.read_text())['metrics']['source_seq']: path.stem.replace('_map', '')
          for path in args.run.glob('online_*_map.json')}
found = set()
with rosbag.Bag(str(args.run/'snapshots.bag')) as bag:
    for _, message, _ in bag.read_messages(topics=['/rog_local/grid']):
        if message.header.seq in wanted:
            occupied = np.frombuffer(bytes(message.occupied), dtype=np.uint8).reshape(message.size)
            np.savez_compressed(str(args.run/(wanted[message.header.seq]+'.npz')),
                                occupied=occupied, origin=[message.origin.x, message.origin.y, message.origin.z],
                                resolution=message.resolution, seq=message.header.seq)
            found.add(message.header.seq)
if found != set(wanted):
    raise RuntimeError('Some visualization source snapshots are absent from the bag')
print('Exported matching source snapshots:', sorted(found))
