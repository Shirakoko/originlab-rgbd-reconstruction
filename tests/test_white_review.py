import json
import struct

import numpy as np
import pytest
import trimesh

from src.visualization.white_review import white_copy,triptych,TOP,GAP


def test_white_geometry_is_not_a_greyscale_vertex_colour(tmp_path):
    mesh=trimesh.creation.box(extents=[1,2,3])
    mesh.visual.vertex_colors=np.tile([240,18,7,255],(len(mesh.vertices),1))
    source=tmp_path/'source.glb'; target=tmp_path/'white.glb'
    model=trimesh.Scene()
    transform=np.eye(4); transform[:3,3]=[1.5,-4,2.7]
    model.add_geometry(mesh,node_name='prop',transform=transform)
    model.export(source,include_normals=True)
    original=source.read_bytes()
    report=white_copy(source,target)
    blob=target.read_bytes()
    doc=json.loads(blob[20:20+struct.unpack_from('<I',blob,12)[0]])
    assert report['triangles']==12 and report['same_indexed_geometry']
    assert doc['materials'][0]['pbrMetallicRoughness']['baseColorFactor']==[1,1,1,1]
    assert set(doc['meshes'][0]['primitives'][0]['attributes'])=={'POSITION','NORMAL'}
    assert 'textures' not in doc and 'images' not in doc
    with pytest.raises(FileExistsError): white_copy(source,target)
    assert source.read_bytes()==original


def test_triptych_panel_order():
    h,w=30,200
    panels=[np.full((h,w,3),v,'B') for v in (10,100,200)]
    im=triptych(panels,('source','mesh','white'),360,60)
    for j,p in enumerate(panels):
        x=j*(w+GAP)
        np.testing.assert_array_equal(im[TOP:TOP+h,x:x+w],p)
