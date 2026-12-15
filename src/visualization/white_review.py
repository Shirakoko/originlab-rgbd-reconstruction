"""A material-only white model and two matched three-column review plates."""
import json
import struct
from pathlib import Path

import cv2
import numpy as np
import trimesh
from trimesh.visual.material import PBRMaterial


def white_copy(source, target):
    """Remove colour data, preserving the indexed geometry and node transforms of the TSDF GLB."""
    target = Path(target)
    if target.exists():
        raise FileExistsError(target)
    scene = trimesh.load_scene(source, process=False)
    material = PBRMaterial(name='Matte white', baseColorFactor=[255,255,255,255],
                           metallicFactor=0., roughnessFactor=1., doubleSided=True)
    for m in scene.geometry.values():
        if not isinstance(m, trimesh.Trimesh):
            raise ValueError("Expected triangle mesh")
        m.visual = trimesh.visual.TextureVisuals(material=material)
    data = scene.export(file_type='glb',include_normals=True)
    doc = json.loads(data[20:20+struct.unpack_from('<I',data,12)[0]])
    if (doc.get('textures') or doc.get('images') or any(set(p['attributes'])!={'POSITION','NORMAL'}
            for m in doc['meshes'] for p in m['primitives'])):
        raise ValueError("Unexpected attributes in white model")
    with target.open('xb') as f:
        f.write(data)
    restored = trimesh.load_scene(target, process=False)
    vertices = faces = 0
    if set(restored.graph.nodes_geometry) != set(scene.graph.nodes_geometry):
        raise ValueError("White mesh node list changed")
    for node in scene.graph.nodes_geometry:
        pose,key = scene.graph[node]
        dst_pose,dst_key = restored.graph[node]
        m,b = scene.geometry[key],restored.geometry[dst_key]
        if (not np.array_equal(pose,dst_pose) or not np.array_equal(m.vertices,b.vertices)
                or not np.array_equal(m.faces,b.faces) or not np.allclose(m.vertex_normals,b.vertex_normals,atol=1e-6)):
            raise ValueError(f"White model geometry changed at {node}")
        vertices+=len(m.vertices)
        faces+=len(m.faces)
    return dict(vertices=vertices, triangles=faces, material="white, nonmetallic, roughness 1",
                same_indexed_geometry=True, normals_preserved=True, color_attributes=False, textures=False)


class RoughRGB:
    """The original unlit TSDF vertex colour, prior to any screenshot/video compression."""
    def __init__(self, ply):
        import open3d as o3d
        self.o3d=o3d
        m=o3d.io.read_triangle_mesh(str(ply))
        self.faces=np.asarray(m.triangles).copy()
        self.rgb=np.asarray(m.vertex_colors).astype('f')
        if not m.has_vertex_colors():
            raise ValueError("Missing registered RGB vertex colours")
        self.scene=o3d.t.geometry.RaycastingScene(nthreads=4)
        self.scene.add_triangles(o3d.core.Tensor(np.asarray(m.vertices).astype('f')),
                                 o3d.core.Tensor(self.faces.astype('uint32')))

    def render(self,rays):
        hit=self.scene.cast_rays(self.o3d.core.Tensor(rays.astype('f')),nthreads=4)
        valid=np.isfinite(hit['t_hit'].numpy())
        image=np.full((*valid.shape,3),77,'B')
        uv=hit['primitive_uvs'].numpy()[valid]
        w=np.column_stack([1-uv.sum(1),uv])
        tri=self.faces[hit['primitive_ids'].numpy()[valid]]
        image[valid]=np.rint(np.clip((self.rgb[tri]*w[:,:,None]).sum(1),0,1)*255).astype('B')
        return image


TOP, GAP, BOTTOM = 36, 4, 28


def triptych(panels, names, frame_id, fps):
    if len(panels)!=3 or len(names)!=3 or any(p.shape!=panels[0].shape for p in panels):
        raise ValueError("Require three equal-sized RGB panels and labels")
    h,w,_=panels[0].shape
    canvas=np.full((TOP+h+BOTTOM,3*w+2*GAP,3),26,'B')
    for j,(p,name) in enumerate(zip(panels,names)):
        x=j*(w+GAP)
        canvas[TOP:TOP+h,x:x+w]=p
        cv2.putText(canvas,f"0{j+1}  {name}",(x+12,25),0,.60,(242,242,242),1,cv2.LINE_AA)
    cv2.putText(canvas,f"Frame {frame_id:03d}    /    {frame_id/fps:05.2f} s      |      Same camera     /     Internal evaluation",
                (12,TOP+h+20),0,.48,(218,218,218),1,cv2.LINE_AA)
    return canvas
