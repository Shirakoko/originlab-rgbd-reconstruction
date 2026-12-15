"""GLB copies of the metric ENU PLY exports, in standard glTF Y-up coordinates."""

import numpy as np
import trimesh
from trimesh.exchange.gltf import export_glb

TO_GLTF = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])


def _colors(colors):
    srgb = np.clip(np.asarray(colors), 0, 1)
    linear = np.where(srgb <= .04045, srgb / 12.92, ((srgb + .055) / 1.055) ** 2.4)
    return np.rint(255 * np.column_stack([linear, np.ones(len(linear))])).astype(np.uint8)


def _material(tree):
    tree["materials"] = [dict(doubleSided=True, pbrMetallicRoughness=dict(metallicFactor=0., roughnessFactor=1.))]
    for mesh in tree["meshes"]:
        for primitive in mesh["primitives"]:
            primitive["material"] = 0


def write_glb(path, name, geometry, *, points=False):
    vertices = np.asarray(geometry.points if points else geometry.vertices) @ TO_GLTF.T
    has_color = geometry.has_colors() if points else geometry.has_vertex_colors()
    colors = _colors(geometry.colors if points else geometry.vertex_colors) if has_color else None
    if points:
        model = trimesh.points.PointCloud(vertices=vertices, colors=colors)
    else:
        normals = np.asarray(geometry.vertex_normals) @ TO_GLTF.T
        model = trimesh.Trimesh(vertices=vertices, faces=np.asarray(geometry.triangles), vertex_normals=normals,
                                vertex_colors=colors, process=False)
    scene = trimesh.Scene()
    scene.add_geometry(model, node_name=name, geom_name=name)
    data = export_glb(scene, include_normals=not points, tree_postprocessor=_material)
    with path.open("xb") as stream:
        stream.write(data)
    reopened = trimesh.load_scene(path, process=False)
    saved, = reopened.geometry.values()
    if (saved.vertices.shape != vertices.shape or not np.allclose(saved.vertices, vertices, atol=1e-6, rtol=1e-6)
            or (not points and not np.array_equal(saved.faces, model.faces))):
        raise ValueError(f"GLB geometry failed read-back: {path}")
    if has_color:
        if points:
            found = saved.colors
        elif saved.visual.kind == "vertex":
            found = saved.visual.vertex_colors
        else:
            found = saved.visual.vertex_attributes.get("color")
        if not np.array_equal(found, colors):
            raise ValueError(f"GLB vertex colours failed read-back: {path}")
    if not points and not np.allclose(saved.vertex_normals, normals, atol=1e-6):
        raise ValueError(f"GLB normals failed read-back: {path}")
