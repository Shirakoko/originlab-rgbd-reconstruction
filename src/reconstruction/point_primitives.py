"""Materialize only primitives returned by a point-cloud RANSAC fit. No residual mesh."""
from collections import Counter
import json
import random
import shapely
from shapely.geometry import Polygon,Point
import pyransac3d as pyrsc
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import open3d as o3d
import trimesh
from trimesh.visual.material import PBRMaterial

from src.reconstruction.cloud_fit import axes
from src.reconstruction.quality import sha256
from src.reconstruction.publish import publish_new
from src.reconstruction.review_export import TO_GLTF
from src.visualization.proxy_depth import camera_rays, count_depth

MATTE_WHITE = dict(name='Primitive matte white',baseColorFactor=[240,240,240,255],
                   metallicFactor=0.,roughnessFactor=1.,doubleSided=True)


def planar_surface(model,pts,cell,seed,footprint_pad=.48):
    """Trace supported regions on the detected plane, with holes, rather than enclosing a room in a quad."""
    tf=np.eye(4); tf[:3,:3]=axes(model['axis']); tf[:3,3]=model['origin']
    uv=(pts-tf[:3,3])@tf[:3,:2]
    offset=uv.min(0)-3*cell
    ij=np.rint((uv-offset)/cell).astype(int)
    shape=tuple((ij.max(0)+4)[::-1])
    if np.prod(shape)>16_000_000: raise ValueError('Component footprint too large')
    mask=np.zeros(shape,'B'); mask[ij[:,1],ij[:,0]]=1
    mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),'B'))
    contours,hierarchy=cv2.findContours(mask,cv2.RETR_CCOMP,cv2.CHAIN_APPROX_SIMPLE)
    polygons=[]
    if hierarchy is None: return None
    for i,contour in enumerate(contours):
        if hierarchy[0,i,3]>=0 or cv2.contourArea(contour)<2: continue
        ring=contour[:,0,:]*cell+offset
        holes=[]; child=hierarchy[0,i,2]
        while child!=-1:
            hole=contours[child]
            if cv2.contourArea(hole)>=4: holes.append(hole[:,0,:]*cell+offset)
            child=hierarchy[0,child,0]
        poly=Polygon(ring,holes).buffer(0).buffer(cell*footprint_pad,join_style='round').simplify(cell*.55)
        polygons.extend(g for g in shapely.get_parts(poly) if g.geom_type=='Polygon' and g.area>=2*cell**2)
    if not polygons: return None
    dims=dict(cell_m=cell,holes=sum(len(x.interiors) for x in polygons),
              area_m2=sum(x.area for x in polygons))
    kind='plane'
    # Test the measured outline, not the filled interior, for a circular planar primitive.
    if len(polygons)==1 and not polygons[0].interiors:
        poly=polygons[0]
        if 4*np.pi*poly.area/poly.length**2>.72 and poly.area>8*cell**2:
            outline=np.array([poly.exterior.interpolate(t,normalized=True).coords[0]
                              for t in np.arange(72)/72])
            # Use an oblique working plane to avoid the upstream aligned-axis rotation singularity.
            rotation=axes([.37,.45,.81])
            rim=np.column_stack((outline,np.zeros(len(outline))))@rotation.T
            saved=random.getstate(); random.seed(seed)
            try:
                with np.errstate(divide='ignore',invalid='ignore'):
                    circle=pyrsc.Circle().fit(rim,thresh=cell*.7,maxIteration=64)
            finally: random.setstate(saved)
            if len(circle.inliers)>=.85*len(rim) and circle.radius>cell:
                centre=np.asarray(circle.center)@rotation
                disk=Point(centre[:2]).buffer(circle.radius,quad_segs=16)
                if disk.intersection(poly).area/disk.union(poly).area>.86:
                    polygons=[disk]; kind='disk'
                    dims.update(radius_m=float(circle.radius),center_uv=centre[:2].tolist())
    triangles=[tri for poly in polygons for tri in shapely.get_parts(shapely.constrained_delaunay_triangles(poly))]
    if not triangles: return None
    flat=np.concatenate([np.asarray(t.exterior.coords)[:3] for t in triangles])
    xy,indices=np.unique(flat,axis=0,return_inverse=True)
    faces=indices.reshape(-1,3)
    a,b,c=xy[faces].transpose(1,0,2); ba=b-a; ca=c-a
    reverse=ba[:,0]*ca[:,1]-ba[:,1]*ca[:,0]<0
    faces[reverse]=faces[reverse,::-1]
    mesh=trimesh.Trimesh(vertices=np.column_stack((xy,np.zeros(len(xy)))),faces=faces,process=False)
    return mesh,tf,dims,kind


def bounded(model,pts,cell,seed,footprint_pad=.48):
    if model['kind']=='plane': return planar_surface(model,pts,cell,seed,footprint_pad)
    if model['kind']!='cylinder': raise ValueError('Unknown pyRANSAC primitive')
    tf=np.eye(4); tf[:3,:3]=axes(model['axis'])
    c=np.asarray(model['origin']); n=tf[:3,2]
    lo,hi=np.quantile((pts-c)@n,[.01,.99])
    if hi-lo<=1e-5: return None
    tf[:3,3]=c+(lo+hi)/2*n
    return (trimesh.creation.cylinder(radius=model['radius'],height=hi-lo,sections=40),tf,
            dict(radius_m=model['radius'],height_m=hi-lo,caps='inferred'),'cylinder')


class Views:
    def __init__(self,path,front_penalty=2.):
        if not np.isfinite(front_penalty) or front_penalty<=0:
            raise ValueError('Front penalty must be positive and finite')
        self.front_penalty=front_penalty
        with np.load(path,allow_pickle=False) as f:
            self.obs, self.ids = f['depth_m'], f['frame_ids'].tolist()
            poses, K = f['T_world_camera'], f['K']
        if (self.obs.ndim!=3 or len(self.obs)<2 or poses.shape!=(len(self.obs),4,4)
                or len(set(self.ids))!=len(self.obs) or len(self.ids)!=len(self.obs)
                or len(np.unique(poses.reshape(len(poses),-1),axis=0))!=len(poses)
                or K.shape!=(3,3) or min(K[0,0],K[1,1])<=0
                or not np.isfinite(poses).all() or not np.isfinite(K).all()):
            raise ValueError('Invalid registered depth views')
        h,w = self.obs.shape[1:]
        self.rays = o3d.core.Tensor(np.asarray([camera_rays(K,t,w,h) for t in poses],dtype='f'))

    def intersect(self,mesh,tf):
        vertices = mesh.vertices@tf[:3,:3].T+tf[:3,3]
        scene = o3d.t.geometry.RaycastingScene(nthreads=4)
        scene.add_triangles(o3d.core.Tensor(vertices.astype('f')),o3d.core.Tensor(mesh.faces.astype('uint32')))
        return scene.cast_rays(self.rays,nthreads=4)['t_hit'].numpy()

    def score(self,z):
        by_view = [count_depth(p,q) for p,q in zip(z,self.obs)]
        good = sum(c['agree'] for c in by_view)
        bad = sum(c['conflicts'] for c in by_view)
        return dict(agree=good,conflicts=bad,support_views=sum(c['agree']>=3 for c in by_view),
                    conflict_fraction=bad/max(good+bad,1))

    def select(self,hits):
        """Prefer first-hit agreement, penalize new free-space conflicts even when other surfaces overlap."""
        obs=self.obs.ravel()
        tol=np.maximum(.28,.025*obs)
        front=np.full(len(obs),np.inf)
        utility=np.full(len(obs),-.18)
        remaining=dict(hits)
        chosen=set()
        while remaining:
            best=None; gain=.8
            for i,(idx,z,value) in remaining.items():
                nearer=z<front[idx]
                delta=np.sum((value-utility[idx])*nearer)
                if delta>gain:
                    best,gain=i,delta
            if best is None: break
            idx,z,value=remaining.pop(best)
            nearer=z<front[idx]; key=idx[nearer]
            front[key]=z[nearer]; utility[key]=value[nearer]
            chosen.add(best)
        return chosen

    def sparse(self,z):
        obs=self.obs.ravel(); z=z.ravel()
        idx=np.flatnonzero(np.isfinite(z)&np.isfinite(obs)&(obs>0))
        z=z[idx]; diff=z-obs[idx]; tol=np.maximum(.28,.025*obs[idx])
        value=np.where(abs(diff)<=tol,1.,np.where(diff<0,-self.front_penalty,0.)).astype('f')
        return idx,z,value

def build(fit_dir, out, views=None, *, front_penalty=2., footprint_pad=.48):
    fit_dir,out = Path(fit_dir), Path(out)
    if out.exists():
        raise FileExistsError(out)
    if not 0 <= footprint_pad <= 1:
        raise ValueError('Footprint pad must be between 0 and 1 cell')
    if views is None and front_penalty!=2.:
        raise ValueError('Front penalty requires registered depth views')
    fit = json.loads((fit_dir/'fit.json').read_text())
    if fit.get('engine')!='pyRANSAC-3D' or fit.get('support_sha256')!=sha256(fit_dir/'support.npz'):
        raise ValueError('Only point-cloud fits are supported')
    with np.load(fit_dir/'support.npz',allow_pickle=False) as f:
        pts, labels = f['xyz'], f['label']
    models = fit['models']
    if (pts.shape!=(len(labels),3) or labels.ndim!=1 or labels.dtype.kind not in 'iu'
            or not len(labels) or not np.isfinite(pts).all() or labels.min() < -1 or labels.max()>=len(models)):
        raise ValueError('Invalid point-support bundle')
    gate = Views(views,front_penalty) if views else None
    scene = trimesh.Scene()
    coordinates = np.eye(4); coordinates[:3,:3] = TO_GLTF
    material = PBRMaterial(**MATTE_WHITE)
    records, keep = [], []
    meshes={}; hits={}
    for i,model in enumerate(models):
        points = pts[labels==i]
        if len(points)!=model['support']:
            raise ValueError(f'Support count mismatch: {i}')
        shape=bounded(model,points,fit['settings']['cell_m'],fit['settings']['seed']+i,footprint_pad)
        if shape is None:
            records.append(dict(fit_index=i,kind=model['kind'],accepted=False,reason='no resolved footprint'))
            continue
        mesh,tf,dims,kind=shape
        z=gate.intersect(mesh,tf) if gate else None
        q=gate.score(z) if gate else None
        ok=q is None or (q['support_views']>=2 and q['conflict_fraction']<=.38)
        node=f"{kind}_{i:04d}"
        rec=dict(node=node,kind=kind,fit_index=i,origin=tf[:3,3].tolist(),
                 axis=tf[:3,2].tolist(),transform_enu=tf.tolist(),dimensions=dims,
                 support=len(points),depth=q,accepted=ok)
        records.append(rec)
        if ok:
            meshes[i]=(mesh,tf)
            if gate: hits[i]=gate.sparse(z)
    selected=gate.select(hits) if gate else set(meshes)
    for rec in records:
        i=rec['fit_index']
        rec['accepted']=i in selected
        if i in selected:
            mesh,tf=meshes[i]; node=rec['node']
            mesh.visual=trimesh.visual.TextureVisuals(material=material)
            scene.add_geometry(mesh,geom_name=node,node_name=node,transform=coordinates@tf)
            keep.append(rec)
    if not keep:
        raise ValueError('No supported primitive passed selection')
    out.parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=out.parent) as tmp:
        stage = Path(tmp)/'export';stage.mkdir()
        path = stage/'primitives.glb'
        scene.export(path)
        check = trimesh.load_scene(path,process=False)
        if set(check.graph.nodes_geometry)!={r['node'] for r in keep}:
            raise ValueError('Primitive GLB node mismatch')
        for s in keep:
            t,k = check.graph[s['node']]
            m = check.geometry[k];src = scene.geometry[s['node']]
            if (not np.allclose(t,coordinates@np.array(s['transform_enu'])) or
                    not np.allclose(m.vertices,src.vertices) or not np.array_equal(m.faces,src.faces)
                    or m.is_watertight!=(s['kind']=='cylinder')):
                raise ValueError(f"Primitive GLB geometry mismatch: {k}")
        report = dict(engine=fit['engine'],version=fit['version'],input_cloud_sha256=fit['input_sha256'],fit_sha256=sha256(fit_dir/'fit.json'),
                      support_sha256=sha256(fit_dir/'support.npz'),glb_sha256=sha256(path),
                      counts=dict(Counter(s['kind'] for s in keep)),triangles=sum(len(m.faces) for m in check.geometry.values()),
                      mode='depth_screened' if gate else 'geometry_only',selection_frames=gate.ids if gate else [],
                      selection_settings=dict(front_penalty=front_penalty if gate else None,
                                              footprint_pad_cells=footprint_pad),
                      material=MATTE_WHITE,
                      candidates=records)
        (stage/'parameters.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
        publish_new(stage,out)
    return report
