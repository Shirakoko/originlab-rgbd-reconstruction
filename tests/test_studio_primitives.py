import numpy as np
import pytest
import trimesh
from trimesh.visual.material import PBRMaterial

from src.reconstruction.review_export import TO_GLTF
from src.visualization.proxy_depth import camera_rays
from src.visualization.studio_primitives import StudioPrimitives, metric_lines


def test_scale_guide_is_world_anchored_and_filters_subpixels():
    xy=np.array([[1,3],[1.5,3.5]])
    width=np.full((2,1),.01)
    np.testing.assert_allclose(metric_lines(xy,width,1.,.018),metric_lines(xy+1,width,1.,.018))
    assert metric_lines(xy,width,1.,.018)[0]>.9
    assert metric_lines(xy,width,1.,.018)[1]==0.
    assert np.all(metric_lines(xy,np.full((2,1),.5),1.,.018)==0)


def test_studio_pass_preserves_open_plane_silhouette(tmp_path):
    verts=np.array([[-2.,-2.,0.],[2.,-2.,0.],[2.,2.,0.],[-2.,2.,0.]])
    m=trimesh.Trimesh(verts@TO_GLTF.T,[[0,1,2],[0,2,3]],process=False)
    m.visual=trimesh.visual.TextureVisuals(material=PBRMaterial(name='Ground'))
    path=tmp_path/'plane.glb'
    s=trimesh.Scene();s.add_geometry(m,node_name='plane_0',geom_name='plane_0');s.export(path)
    model=dict(node='plane_0',kind='plane',origin=[0.,0.,0.],axis=[0.,0.,1.])
    p=StudioPrimitives(path,[model],[0,0,0])
    T=np.diag([1.,-1.,-1.,1.]); T[2,3]=5
    K=np.array([[48.,0,31.5],[0,48.,31.5],[0,0,1.]])
    rays=camera_rays(K,T,64,64)
    hit=np.isfinite(p.depth(rays))
    im,stats=p.render(rays,48.,telemetry=True)
    assert hit.any() and not hit.all()
    np.testing.assert_array_equal(hit,np.any(im!=[44,51,58],axis=-1))
    assert stats['ground_pixels']==0
    guided=StudioPrimitives(path,[model],[0,0,0],ground_grid=True)
    overlay,stats=guided.render(rays,48.,telemetry=True)
    assert stats['ground_pixels']==hit.sum() and stats['dominant_grey_fraction']<.5
    np.testing.assert_array_equal(hit,np.any(overlay!=[44,51,58],axis=-1))
    with pytest.raises(ValueError,match='fitted surfaces'):
        StudioPrimitives(path,[],[0,0,0])
