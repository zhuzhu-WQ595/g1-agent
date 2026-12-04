"""Estimate dominant plane orientation from a sample; write previews and a sampled PCD."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

source=Path('/home/pc/scans.pcd')
out=Path('data/pcd-inspection')
with source.open('rb') as f:
    while f.readline().strip()!=b'DATA binary': pass
    offset=f.tell()
raw=np.memmap(source,dtype='<f4',mode='r',offset=offset,shape=(34706427,8))
p=np.array(raw[::70,:3],dtype=float)
p=p[np.isfinite(p).all(axis=1)]
lo,hi=np.percentile(p,[.5,99.5],axis=0)
p=p[((p>=lo)&(p<=hi)).all(axis=1)]
rng=np.random.default_rng(42)
fit=p[rng.choice(len(p),min(15000,len(p)),replace=False)]
best=None
for _ in range(700):
    a,b,c=fit[rng.choice(len(fit),3,replace=False)]
    n=np.cross(b-a,c-a)
    length=np.linalg.norm(n)
    if length<1e-6: continue
    n/=length
    dist=np.abs((fit-a)@n)
    mask=dist<.08
    if best is None or mask.sum()>best[0]: best=(int(mask.sum()),n,a,mask)
_,_,_,mask=best
center=fit[mask].mean(axis=0)
_,_,vt=np.linalg.svd(fit[mask]-center,full_matrices=False)
n=vt[-1]
if n[2]<0: n=-n
# A dominant plane may be a wall; orientation remains a hypothesis.
x=np.array([1.,0.,0.]); x-=n*np.dot(x,n); x/=np.linalg.norm(x)
y=np.cross(n,x)
rotation=np.stack((x,y,n))
q=(p-center)@rotation.T
counts,edges=np.histogram(q[:,2],bins=np.arange(q[:,2].min(),q[:,2].max()+.05,.05))
peaks=[]
for idx in np.argsort(counts)[::-1]:
    height=float((edges[idx]+edges[idx+1])/2)
    if all(abs(height-h)>.5 for h in peaks): peaks.append(height)
    if len(peaks)==6: break
fig,axes=plt.subplots(2,3,figsize=(16,9),constrained_layout=True)
for ax,(a,b,title) in zip(axes[0],[(0,1,'Aligned XY'),(0,2,'Aligned XZ'),(1,2,'Aligned YZ')]):
    ax.scatter(q[:,a],q[:,b],s=.08,c=q[:,2],cmap='turbo',rasterized=True)
    ax.set(title=title,xlabel='XYZ'[a],ylabel='XYZ'[b]); ax.set_aspect('equal'); ax.grid(alpha=.2)
axes[1,0].plot((edges[:-1]+edges[1:])/2,counts)
axes[1,0].set(title='Height distribution (candidate plane frame)',xlabel='Z',ylabel='Sample count')
for ax,h in zip(axes[1,1:],peaks[:2]):
    selected=q[np.abs(q[:,2]-h)<.12]
    ax.scatter(selected[:,0],selected[:,1],s=.5)
    ax.set(title=f'Slice Z={h:.2f} +/- 0.12',xlabel='X',ylabel='Y'); ax.set_aspect('equal'); ax.grid(alpha=.2)
fig.savefig(out/'aligned-projections.png',dpi=160)
plt.close(fig)
transform=np.eye(4); transform[:3,:3]=rotation; transform[:3,3]=-rotation@center
report={'source':str(source),'method':'dominant-plane RANSAC, then SVD refinement; gravity not verified',
        'ransac_inliers':best[0],'fit_sample':len(fit),'normal_original':n.tolist(),
        'tilt_degrees':float(np.degrees(np.arccos(n[2]))),'transform_original_to_candidate':transform.tolist(),
        'candidate_slice_heights':peaks,'sample_points':len(q)}
(out/'alignment.json').write_text(json.dumps(report,indent=2))
with (out/'aligned-sample.pcd').open('wb') as f:
    f.write((f'# Sample only; candidate orientation, not gravity-verified\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(q)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(q)}\nDATA binary\n').encode())
    f.write(q.astype('<f4').tobytes())
print(json.dumps(report,indent=2))
