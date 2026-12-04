"""Memory-map an XYZ float32 binary PCD and render sampled orthographic views."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

parser = argparse.ArgumentParser()
parser.add_argument('pcd', type=Path)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
header = {}
with args.pcd.open('rb') as stream:
    while True:
        line = stream.readline()
        if not line:
            raise ValueError('Missing DATA header')
        words = line.decode('ascii').strip().split()
        if not words or words[0].startswith('#'):
            continue
        header[words[0]] = words[1:]
        if words[0] == 'DATA':
            offset = stream.tell()
            break
assert header['DATA'] == ['binary'], 'Only uncompressed binary PCD supported'
fields = header['FIELDS']
assert all(x == '4' for x in header['SIZE'])
assert all(x == 'F' for x in header['TYPE'])
assert all(x == '1' for x in header['COUNT'])
count = int(header['POINTS'][0])
assert args.pcd.stat().st_size-offset == count*len(fields)*4
cloud = np.memmap(args.pcd, dtype='<f4', mode='r', offset=offset,
                  shape=(count, len(fields)))
sample = np.asarray(cloud[::max(1, count//500000)])[:, [fields.index(x) for x in ('x','y','z')]]
sample = sample[np.isfinite(sample).all(axis=1)]
lo, hi = np.percentile(sample, [0.5,99.5], axis=0)
mask = ((sample >= lo) & (sample <= hi)).all(axis=1)
core = sample[mask]
args.output.mkdir(parents=True, exist_ok=True)
fig, axes = plt.subplots(2, 3, figsize=(17,10), constrained_layout=True)
for row, points in enumerate((sample, core)):
    for col, (a,b,title) in enumerate(((0,1,'XY'),(0,2,'XZ'),(1,2,'YZ'))):
        ax=axes[row,col]
        artist=ax.scatter(points[:,a],points[:,b],s=0.08,c=points[:,2],
                          cmap='turbo',vmin=lo[2],vmax=hi[2],rasterized=True)
        ax.set(xlabel='XYZ'[a]+' (coordinate units)',ylabel='XYZ'[b]+' (coordinate units)',
               title=title+(' / full sample' if row==0 else ' / central 99% bounds'))
        ax.set_aspect('equal', adjustable='box')
        ax.grid(alpha=.2)
fig.colorbar(artist,ax=axes.ravel().tolist(),label='Original Z (not verified height)',shrink=.65)
fig.savefig(args.output/'projections.png',dpi=180)
plt.close(fig)
cov=np.cov(core.T)
values,vectors=np.linalg.eigh(cov)
stats={'source':str(args.pcd),'points':count,'sample_points':len(sample),
       'sample_min':sample.min(axis=0).tolist(),'sample_max':sample.max(axis=0).tolist(),
       'percentile_0_5':lo.tolist(),'percentile_99_5':hi.tolist(),
       'pca_variances':values.tolist(),'pca_axes_columns':vectors.tolist(),
       'note':'Sampled statistics. Units and gravity direction unverified; percentile crop is preview only.'}
(args.output/'inspection.json').write_text(json.dumps(stats,indent=2),encoding='utf-8')
print(json.dumps(stats,indent=2))
