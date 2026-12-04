"""Build a small voxel-surface MuJoCo preview from the aligned sample.

Occupied cells are boxes, not a watertight reconstruction. Do not infer free space
from absent points. Floor support is a separately identified synthetic plane.
"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path(__file__).resolve().parents[1]
folder=root/'data/pcd-inspection'
source=folder/'aligned-sample.pcd'
with source.open('rb') as f:
    while f.readline().strip()!=b'DATA binary': pass
    offset=f.tell()
p=np.fromfile(source,dtype='<f4',offset=offset).reshape(-1,3)
bounds=np.array([[-12,-4],[-4,4],[-.2,3.]])
voxel=.2
transform=np.array(json.loads((folder/'alignment.json').read_text())['transform_original_to_candidate'])
original=Path('/home/pc/scans.pcd')
with original.open('rb') as f:
    while f.readline().strip()!=b'DATA binary': pass
    original_offset=f.tell()
raw=np.memmap(original,dtype='<f4',mode='r',offset=original_offset,shape=(34706427,8))
parts=[]
crop_count=0
for start in range(0,len(raw),500000):
    chunk=np.asarray(raw[start:start+500000,:3],dtype=float)@transform[:3,:3].T+transform[:3,3]
    chunk=chunk[np.isfinite(chunk).all(axis=1)&((chunk>=bounds[:,0])&(chunk<=bounds[:,1])).all(axis=1)]
    crop_count+=len(chunk)
    parts.append(np.unique(np.floor(chunk/voxel).astype(int),axis=0))
cells=np.unique(np.concatenate(parts),axis=0)
centers=(cells+.5)*voxel
# Find a spawn with sampled floor nearby and clearance from sampled obstacles.
obstacles=centers[(centers[:,2]>.2)&(centers[:,2]<1.8)]
floor=centers[abs(centers[:,2])<.21]
candidates=np.array([(x,y) for x in np.arange(-10.5,-5.5,.4) for y in np.arange(-2.5,2.5,.4)])
scores=[]
for c in candidates:
    clearance=np.linalg.norm(obstacles[:,:2]-c,axis=1).min() if len(obstacles) else 10
    floor_distance=np.linalg.norm(floor[:,:2]-c,axis=1).min() if len(floor) else 10
    scores.append(clearance if floor_distance<.3 else -1)
spawn=candidates[int(np.argmax(scores))]
assert max(scores)>.65, 'No plausible spawn clearance found'
centers[:,:2]-=spawn
scene=root/'workspace/src/g1_bringup/mjcf/g1_pcd_room_scene.xml'
lines=['<mujoco model="g1_pcd_room_scene">','  <include file="g1_29dof.xml"/>',
'  <statistic center="0 0 1" extent="7"/>','  <worldbody>',
'    <light pos="0 0 6" dir="0 0 -1" directional="true"/>',
'    <camera name="d435i" mode="fixed" fovy="58" resolution="848 480" pos="0 0 1"/>',
'    <camera name="chest_d435i" mode="fixed" fovy="58" resolution="848 480" pos="0 0 1"/>',
'    <!-- Synthetic support only: excluded from LiDAR group 2. -->',
'    <geom name="synthetic_support" type="plane" size="8 8 .05" group="0" rgba=".4 .4 .4 1"/>']
for i,c in enumerate(centers):
    lines.append(f'    <geom name="sample_voxel_{i}" type="box" pos="{c[0]:.3f} {c[1]:.3f} {c[2]:.3f}" size=".1 .1 .1" group="2" contype="0" conaffinity="0" rgba=".65 .72 .8 1"/>')
lines+=['  </worldbody>','</mujoco>']
scene.write_text('\n'.join(lines)+'\n')
report={'input':str(original),'aligned_crop_bounds':bounds.tolist(),'voxel_size':voxel,
        'crop_source_points':crop_count,'occupied_voxels':len(centers),'spawn_in_aligned_frame':spawn.tolist(),
        'sample_obstacle_clearance':max(scores),'scene':str(scene),
        'limitations':['voxelized measured surfaces, not watertight mesh','orientation and units unverified',
                      'synthetic collision support is not scanned','voxel geometry has no robot collisions']}
(folder/'room-scene.json').write_text(json.dumps(report,indent=2))
fig,ax=plt.subplots(figsize=(8,8))
ax.scatter(centers[:,0],centers[:,1],s=5,c=centers[:,2],cmap='turbo')
ax.plot(0,0,'rx',ms=14);ax.set_aspect('equal');ax.set(title='Cropped voxel scene / red: spawn',xlabel='X',ylabel='Y')
fig.savefig(folder/'room-scene.png',dpi=150);plt.close(fig)
print(json.dumps(report,indent=2))
