"""Seeded pyRANSAC-3D proposals on XYZ; split support into spatially connected components."""
from collections import Counter
from importlib.metadata import version
import json
from pathlib import Path
import random
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import open3d as o3d
import pyransac3d as pyrsc

from src.reconstruction.quality import sha256
from src.reconstruction.publish import publish_new


def axes(normal):
    z=np.asarray(normal,dtype=float); z=z/np.linalg.norm(z)
    x=np.cross(np.eye(3)[abs(z).argmin()],z); x/=np.linalg.norm(x)
    return np.column_stack((x,np.cross(z,x),z))


def components(plane_xy,cell,limit):
    ij=np.floor((plane_xy-plane_xy.min(0))/cell).astype(int)+2
    shape=tuple((ij.max(0)+3)[::-1])
    if np.prod(shape)>16_000_000:
        return []
    mask=np.zeros(shape,'B'); mask[ij[:,1],ij[:,0]]=1
    mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),'B'))
    _,lab=cv2.connectedComponents(mask)
    ids=lab[ij[:,1],ij[:,0]]
    return [np.flatnonzero(ids==j) for j,n in enumerate(np.bincount(ids)) if j and n>=limit]


def read_xyz(path):
    with path.open('rb') as f:
        if f.readline(100).strip()!=b'ply':
            raise ValueError('Expected point-cloud PLY')
        while f.tell()<65536:
            fields=f.readline(4096).split()
            if fields==[b'end_header']: break
            if not fields or (fields[:2]==[b'element',b'face'] and int(fields[2])>0):
                raise ValueError('Expected points, not triangle mesh or incomplete PLY')
        else: raise ValueError('Malformed PLY header')
    cloud=o3d.io.read_point_cloud(str(path))
    p=np.asarray(cloud.points)
    if not len(p) or not np.isfinite(p).all(): raise ValueError('Invalid point coordinates')
    return cloud


def fit_cloud(path,out,*,epsilon=.065,cell=.22,min_support=90,seed=27):
    path,out=Path(path),Path(out)
    if out.exists(): raise FileExistsError(out)
    if not np.isfinite([epsilon,cell]).all() or min(epsilon,cell)<=0 or min_support<12:
        raise ValueError('Positive metric scales and min-support >=12 required')
    cloud=read_xyz(path); p=np.asarray(cloud.points)
    # Local normals restrict cross-surface leakage without making missing or noisy
    # normals a reason to discard input points. No normals are sent to the library.
    cov=np.asarray(cloud.estimate_point_covariances(cloud,o3d.geometry.KDTreeSearchParamHybrid(
        radius=cell*1.8,max_nn=40)))
    ev,basis=np.linalg.eigh(cov)
    clean=(ev[:,1]>1e-10)&(ev[:,0]<.32*ev[:,1])&(ev[:,1]>.06*ev[:,2])
    normals=basis[:,:,0].copy(); del cov,ev,basis
    labels=np.full(len(p),-1,'i'); models=[]
    rng=np.random.default_rng(seed); saved=random.getstate(); random.seed(seed)

    def sample(ix,n):
        return p[ix if len(ix)<=n else rng.choice(ix,n,replace=False)]

    def add(kind,ix,axis,origin,**extra):
        labels[ix]=len(models)
        models.append(dict(kind=kind,axis=axis.tolist(),origin=origin.tolist(),support=len(ix),**extra))

    def planes(ix,rounds,floor):
        for _ in range(rounds):
            ix=ix[labels[ix]<0]
            if len(ix)<floor: break
            probe=sample(ix,2048)
            fit=pyrsc.Plane().fit(probe,thresh=epsilon,maxIteration=100)
            if len(fit.equation)!=4: break
            n=np.array(fit.equation[:3]); d=fit.equation[3]
            mask=(abs(p[ix]@n+d)<=epsilon)&(~clean[ix]|(abs(normals[ix]@n)>.78))
            pick=ix[mask]
            if len(pick)<floor: break
            # Refine the library's winning consensus, then re-evaluate every source point.
            centre=p[pick].mean(0)
            n=np.linalg.eigh((p[pick]-centre).T@(p[pick]-centre))[1][:,0]
            if n[abs(n).argmax()]<0: n=-n
            d=-centre@n
            pick=ix[(abs(p[ix]@n+d)<=epsilon)&(~clean[ix]|(abs(normals[ix]@n)>.78))]
            if len(pick)<floor: break
            frame=axes(n)
            for group in components((p[pick]-centre)@frame[:,:2],cell,floor):
                sub=pick[group]; loc=p[sub].mean(0); loc-=n*(loc@n+d)
                add('plane',sub,n,loc)
            # Do not repeatedly propose the same rejected fragment in this pass.
            ix=ix[~np.isin(ix,pick)]

    try:
        whole=np.arange(len(p))
        planes(whole,26,max(min_support*5,int(.0015*len(p))))
        # Two shifted local passes avoid a single global plane monopolizing steps and props.
        for shift in (0.,.5):
            rest=np.flatnonzero(labels<0)
            if not len(rest): break
            tile=cell*30
            _,ids=np.unique(np.floor(p[rest]/tile+shift).astype('i'),axis=0,return_inverse=True)
            order=np.argsort(ids,kind='stable')
            for group in np.split(rest[order],np.flatnonzero(np.diff(ids[order]))+1):
                if len(group)<min_support: continue
                # Compete for curved surfaces before peeling local tangent planes.
                if shift==0 and len(group)>=2*min_support:
                    probe=sample(group,420)
                    with np.errstate(invalid='ignore',divide='ignore'):
                        result=pyrsc.Cylinder().fit(probe,thresh=epsilon,maxIteration=65)
                    if len(result.axis)==3 and len(result.inliers)>=.42*len(probe) and 2*epsilon<result.radius<tile*.42:
                        n=np.array(result.axis); c=np.array(result.center); r=float(result.radius)
                        delta=p[group]-c; height=delta@n
                        radial=delta-height[:,None]*n
                        distance=np.linalg.norm(radial,axis=1)
                        good=(abs(distance-r)<epsilon)&(~clean[group]|(abs(np.einsum('ij,ij->i',normals[group],radial))>.78*distance))
                        if good.sum()>=min_support:
                            xy=radial[good]@axes(n)[:,:2]
                            angles=np.arctan2(xy[:,1],xy[:,0])
                            if len(np.unique(np.floor((angles+np.pi)*8/np.pi)))>=9 and np.ptp(height[good])>3*epsilon:
                                add('cylinder',group[good],n,c,radius=r)
                planes(group,8 if shift==0 else 4,min_support)
            print(f'Local pass {shift:g}: {len(models)} connected supports',flush=True)
    finally:
        random.setstate(saved)
    if not models: raise ValueError('No supported pyRANSAC-3D primitives')
    out.parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=out.parent) as tmp:
        stage=Path(tmp)/'fit'; stage.mkdir()
        np.savez_compressed(stage/'support.npz',xyz=p.astype('f'),label=labels)
        report=dict(engine='pyRANSAC-3D',version=version('pyransac3d'),input_kind='point_cloud',
                    input_sha256=sha256(path),input_points=len(p),unassigned_samples=int((labels<0).sum()),
                    settings=dict(epsilon_m=epsilon,cell_m=cell,min_support=min_support,seed=seed),
                    groups=dict(Counter(m['kind'] for m in models)),models=models,
                    support_sha256=sha256(stage/'support.npz'))
        (stage/'fit.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
        publish_new(stage,out)
    return report


def cli(args):
    r=fit_cloud(args.cloud,args.out,epsilon=args.epsilon,cell=args.cell,min_support=args.min_support,seed=args.seed)
    print(f"{r['input_points']:,} XYZ points: {r['groups']}",flush=True)
    return 0
