"""Drafting-light pass for point-fitted planes and capped cylinders."""
import numpy as np
import open3d as o3d
import trimesh

from src.visualization.proxy_depth import ProxyScene


def metric_lines(p, footprint, period, width):
    """Pixel-filter a world-anchored grid. Drop subpixel repeats in the distance."""
    dist=np.abs((p+.5*period)%period-.5*period)
    strength=np.clip((.5*footprint+width-dist)/footprint,0,1)
    return strength.max(axis=1)*np.clip(1-2.5*footprint[:,0]/period,0,1)


class StudioPrimitives(ProxyScene):
    def __init__(self, path, models, target, *, ground_grid=False):
        super().__init__(path)
        by_name={m['node']:m for m in models if 'node' in m}
        if set(self.node_names.values())!=set(by_name):
            raise ValueError("Studio pass requires only the recorded fitted surfaces")
        order=[by_name[self.node_names[i]] for i in range(len(self.node_names))]
        self.origins=np.asarray([m['origin'] for m in order],dtype='f')
        self.axes=np.asarray([m['axis'] for m in order],dtype='f')
        self.curved=np.array([m['kind']=='cylinder' for m in order])
        self.horizontal=np.zeros(len(order),dtype=bool)
        if ground_grid:
            surfaces=trimesh.load_scene(path,process=False)
            areas=np.array([surfaces.geometry[surfaces.graph[self.node_names[i]][1]].area
                            for i in range(len(self.node_names))])
            self.horizontal=(~self.curved)&(abs(self.axes[:,2])>.89)&(areas>=9.)
        self.target=np.asarray(target,dtype='f')
        # Stationary local point lights augment a directional key; nothing sticks to the camera.
        self.lamps=np.array([[-9,8,5],[12,-8,8]],dtype='f')+self.target

    def render(self,rays,pixel_focal,*,telemetry=False):
        rays=np.ascontiguousarray(rays,dtype='f')
        first=self.scene.cast_rays(o3d.core.Tensor(rays),nthreads=4)
        z=first['t_hit'].numpy()
        ok=np.isfinite(z)
        rgb=np.empty((*ok.shape,3),'B')
        rgb[:]=(44,51,58)  # flat matte for misses. Never extend the ground into the empty area.
        if not ok.any():
            return (rgb,dict(hit=0)) if telemetry else rgb
        depth=z[ok]
        ids=first['geometry_ids'].numpy()[ok].astype(np.intp)
        p=rays[ok,:3]+depth[:,None]*rays[ok,3:]
        geom_n=first['primitive_normals'].numpy()[ok].copy()
        n=geom_n.copy()
        # Cylinder caps retain their actual face normals.
        curve=self.curved[ids] & (abs((geom_n*self.axes[ids]).sum(axis=1))<.5)
        if curve.any():
            rel=p[curve]-self.origins[ids[curve]]
            axis=self.axes[ids[curve]]
            radial=rel-np.sum(rel*axis,axis=1)[:,None]*axis
            n[curve]=radial/np.maximum(np.linalg.norm(radial,axis=1,keepdims=True),1e-6)
        n[np.sum(n*rays[ok,3:],axis=1)>0]*=-1
        geom_n[np.sum(geom_n*rays[ok,3:],axis=1)>0]*=-1
        start=p+geom_n*.015

        def visibility(direction,max_dist):
            direction=np.broadcast_to(direction,n.shape)
            distances=self.scene.cast_rays(o3d.core.Tensor(np.column_stack([start,direction]).astype('f')),
                                          nthreads=4)['t_hit'].numpy()
            return np.minimum(distances/max_dist,1.)

        key=np.array([-.63,-.49,.58],dtype='f');key/=np.linalg.norm(key)
        # Three deterministic short probes in the normal hemisphere: contact shading, not painted outlines.
        helper=np.zeros_like(n);helper[:,2]=1
        helper[abs(n[:,2])>.87]=[0,1,0]
        u=np.cross(n,helper);u/=np.maximum(np.linalg.norm(u,axis=1,keepdims=True),1e-6)
        v=np.cross(n,u)
        ao=np.zeros(len(n),dtype='f')
        for x,y in ((1.,0.),(-.5,.8660254),(-.5,-.8660254)):
            ao+=visibility(.6*n+.8*(u*x+v*y),1.55)/3
        key_vis=visibility(key,100.)>=1.
        light=.26+.13*(.5+.5*n[:,2])+.44*np.maximum(n@key,0)*(.15+.85*key_vis)
        for lamp,power in zip(self.lamps,(.49,.34)):
            d=lamp-p
            dist=np.maximum(np.linalg.norm(d,axis=1),.01)
            d/=dist[:,None]
            light+=power*np.maximum(np.sum(n*d,axis=1),0)/(1+(dist/14)**2)*(.25+.75*(visibility(d,dist)>=1))
        tone=222*np.sqrt(np.clip(light*(.58+.42*ao),.09,1.12))
        ground=self.horizontal[ids] & (abs(geom_n[:,2])>.89)
        if ground.any():
            # Floor-only survey grid; derivatives on a tilted floor grow at grazing angles.
            view=rays[ok,3:][ground]
            incidence=abs(np.sum(view*n[ground],axis=1))/np.linalg.norm(view,axis=1)
            width=(depth[ground]/pixel_focal/np.maximum(incidence,.08)).clip(.008,4.)[:,None]
            xy=p[ground,:2]
            fine=metric_lines(xy,width,1.,.018);major=metric_lines(xy,width,5.,.032)
            tone[ground]*=1-.15*fine-.10*major
        tone=np.clip(tone,0,245)
        # Slightly cooler background, achromatic surfaces. Gentle distance fade for depth ordering.
        haze=np.minimum(depth/130,.25)
        tone=tone*(1-haze)+122*haze
        rgb[ok]=np.uint8(tone[:,None]+.5)
        if telemetry:
            _,counts=np.unique(rgb[ok,0],return_counts=True)
            return rgb,dict(hit=int(ok.sum()),ground_pixels=int(ground.sum()),cylinder_pixels=int(curve.sum()),
                            dominant_grey_fraction=float(counts.max()/ok.sum()),
                            hit_p10_p50_p90=np.percentile(rgb[ok,0],[10,50,90]).tolist())
        return rgb
