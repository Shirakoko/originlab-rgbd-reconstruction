"""First-hit metric depth and neutral lighting for review GLBs in the ENU world."""
import numpy as np
import open3d as o3d
import trimesh

from src.reconstruction.review_export import TO_GLTF


class ProxyScene:
    def __init__(self, path):
        self.scene=o3d.t.geometry.RaycastingScene(nthreads=4)
        loaded=trimesh.load_scene(path,process=False)
        self.shades={}
        self.node_names={}
        for name in loaded.graph.nodes_geometry:
            t,key=loaded.graph[name]
            m=loaded.geometry[key].copy()
            m.apply_transform(t)
            m.vertices=m.vertices @ TO_GLTF
            idx=self.scene.add_triangles(o3d.core.Tensor(m.vertices.astype('f')),
                                         o3d.core.Tensor(m.faces.astype('uint32')))
            self.shades[idx]=158 if m.visual.material.name=='Ground' else 190
            self.node_names[idx]=name
        self.palette=np.array([self.shades[i] for i in range(len(self.shades))])

    def depth(self,rays):
        return self.scene.cast_rays(o3d.core.Tensor(rays.astype('f')),nthreads=4)['t_hit'].numpy()

    def shade(self,rays,*,uniform=None):
        rays=rays.astype('f')
        first=self.scene.cast_rays(o3d.core.Tensor(rays),nthreads=4)
        z=first['t_hit'].numpy()
        ok=np.isfinite(z)
        shade=np.full(z.shape,77,dtype='B')
        if not ok.any(): return np.repeat(shade[...,None],3,axis=-1)
        n=first['primitive_normals'].numpy()[ok].copy()
        n[(n*rays[ok,3:]).sum(axis=1)>0]*=-1
        sun=np.array([.24,-.48,.84],dtype='f'); sun/=np.linalg.norm(sun)
        pts=rays[ok,:3]+rays[ok,3:]*z[ok,None]
        shadow=np.column_stack((pts+n*.012,np.broadcast_to(sun,n.shape))).astype('f')
        blocked=self.scene.test_occlusions(o3d.core.Tensor(shadow),nthreads=4).numpy()
        base=self.palette[first['geometry_ids'].numpy()[ok]] if uniform is None else uniform
        shade[ok]=np.clip(base*(.49+.08*n[:,2]+.45*np.maximum(n@sun,0)*np.where(blocked,.12,1)),0,255)
        return np.repeat(shade[...,None],3,axis=-1)


def camera_rays(K,pose,width,height,stride=1):
    v,u=np.mgrid[:height:stride,:width:stride]
    directions=np.stack((u,v,np.ones_like(u)),axis=-1)@np.linalg.inv(K).T@pose[:3,:3].T
    return np.concatenate((np.broadcast_to(pose[:3,3],directions.shape),directions),axis=-1)


def count_depth(pred, measured):
    if pred.shape != measured.shape: raise ValueError("Depth raster dimensions differ")
    valid=np.isfinite(measured)&(measured>0)
    both=valid & np.isfinite(pred)
    tol=np.maximum(.28,.025*measured)
    return dict(observed=int(valid.sum()),hits=int(both.sum()),
                agree=int((both & (abs(pred-measured)<=tol)).sum()),
                conflicts=int((both & (pred<measured-tol)).sum()))
