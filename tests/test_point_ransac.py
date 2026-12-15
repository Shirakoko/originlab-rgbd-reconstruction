import numpy as np
import open3d as o3d
import pytest
import trimesh
from shapely.geometry import Point, Polygon

from src.reconstruction.cloud_fit import fit_cloud
from src.reconstruction.point_primitives import bounded, build, Views


def test_mesh_ply_is_not_a_point_source(tmp_path):
    path=tmp_path/'mesh.ply'
    trimesh.creation.box().export(path)
    with pytest.raises(ValueError,match='not triangle mesh'):
        fit_cloud(path,tmp_path/'fit')
    assert not (tmp_path/'fit').exists()


def test_planar_export_preserves_resolved_opening():
    y,x=np.mgrid[-16:17,-16:17]
    keep=(abs(x)>5)|(abs(y)>5)
    pts=np.column_stack((x[keep],y[keep],np.zeros(keep.sum())))*.1
    model=dict(kind='plane',axis=[0,0,1],origin=[0,0,0])
    m,t,d,kind=bounded(model,pts,.1,27)
    assert kind=='plane' and d['holes']==1 and not m.is_watertight
    assert not any(Polygon(m.vertices[f,:2]).covers(Point(0,0)) for f in m.faces)
    assert np.allclose(t[:3,2],[0,0,1])


def test_cylinder_export_bounds_from_observed_axis_span():
    pts=np.array([[np.cos(i),np.sin(i),i/10] for i in range(21)])
    m,t,d,k=bounded(dict(kind='cylinder',axis=[0,0,1],origin=[0,0,0],radius=1.),pts,.1,27)
    assert m.is_watertight and k=='cylinder' and d['radius_m']==1.
    assert t[2,3]==pytest.approx(1.) and d['height_m']==pytest.approx(1.96)


def test_footprint_pad_changes_extent_not_plane():
    y,x=np.mgrid[0:10,0:22]
    pts=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size)))*.1
    model=dict(kind='plane',axis=[0,0,1],origin=[0,0,0])
    narrow,tf,_,kind=bounded(model,pts,.1,27,footprint_pad=.2)
    wide,_,_,_=bounded(model,pts,.1,27,footprint_pad=.48)
    assert kind=='plane' and narrow.area<wide.area
    assert np.all(narrow.vertices[:,2]==0) and np.allclose(tf[:3,2],[0,0,1])


def test_scene_selection_does_not_add_occluder_or_duplicate(tmp_path):
    poses=np.tile(np.eye(4),(2,1,1)); poses[1,0,3]=.02
    path=tmp_path/'views.npz'
    np.savez(path,depth_m=np.full((2,9,9),3.),K=[[8.,0,4],[0,8.,4],[0,0,1]],
             frame_ids=[0,1],T_world_camera=poses)
    gate=Views(path)
    good=np.full(gate.obs.shape,3.); bad=good-1.
    assert gate.score(good)['support_views']==2 and gate.score(bad)['conflict_fraction']==1.
    assert gate.select({0:gate.sparse(bad),1:gate.sparse(good),2:gate.sparse(good)})=={1}
    mixed=np.full(gate.obs.shape,np.inf)
    mixed.flat[:40]=3.
    mixed.flat[40:60]=2.
    strict=Views(path,front_penalty=3.)
    assert gate.select({0:gate.sparse(mixed)})=={0}
    assert strict.select({0:strict.sparse(mixed)})==set()
    with pytest.raises(ValueError,match='penalty'):
        Views(path,front_penalty=float('nan'))


def test_real_pyransac_fit_to_glb_and_no_overwrite(tmp_path):
    y,x=np.mgrid[-20:21,-25:26]
    points=np.column_stack((x.ravel()*.05,y.ravel()*.05,np.zeros(x.size)))
    cloud=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    src=tmp_path/'points.ply'; fit=tmp_path/'fit'; out=tmp_path/'out'
    assert o3d.io.write_point_cloud(str(src),cloud)
    r=fit_cloud(src,fit,epsilon=.025,cell=.1,min_support=60,seed=27)
    assert r['engine']=='pyRANSAC-3D' and r['groups']=={'plane':1}
    with np.load(fit/'support.npz') as f:
        assert np.allclose(f['xyz'],points)
        assert np.all(f['label']==0)
    exported=build(fit,out)
    assert exported['counts']=={'plane':1} and exported['mode']=='geometry_only'
    glb=trimesh.load_scene(out/'primitives.glb',process=False)
    materials=[m.visual.material for m in glb.geometry.values()]
    assert all(m.name=='Primitive matte white' and m.metallicFactor==0 and m.roughnessFactor==1
               for m in materials)
    with pytest.raises(FileExistsError): build(fit,out)
