"""Build an editable director's blockout from a staged, metric layout, not a scan."""

import json
from pathlib import Path

import numpy as np
import trimesh
import yaml
from trimesh.exchange.gltf import export_glb
from trimesh.visual.material import PBRMaterial

from src.reconstruction.review_export import TO_GLTF


def _vector(value, n, label, *, positive=False):
    vals = np.asarray(value, dtype=float)
    if vals.shape != (n,) or not np.isfinite(vals).all() or (positive and (vals <= 0).any()):
        raise ValueError(f"Invalid {label}: expected {n} finite {'positive ' if positive else ''}values")
    return vals


def _placement(item):
    transform = np.eye(4)
    yaw, = _vector([item.get("yaw", 0)], 1, "yaw")
    c, s = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
    transform[:2, :2] = [[c, -s], [s, c]]
    transform[:3, 3] = _vector(item.get("at", [0, 0, 0]), 3, "at")
    return transform


def _stairs(length, width, height, n):
    """A single closed stepped prism. The flight ascends along its local +X."""
    # CCW side profile in X/Z, seen from -Y. Base/back corner sees every edge.
    ring = [(length, 0.)]
    for i in range(n, 0, -1):
        z = height * i / n
        ring.extend([(length * i/n, z), (length * (i-1)/n, z)])
    ring.append((0., 0.))
    k = len(ring)
    verts = [[x - length/2, y, z] for y in (-width/2, width/2) for x, z in ring]
    faces = []
    for i in range(1, k-1):
        faces.extend([(0, i, i+1), (k, k+i+1, k+i)])
    for i in range(k):
        j = (i+1) % k
        faces.extend([(i, k+i, k+j), (i, k+j, j)])
    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def _primitive(item):
    shape = item["shape"]
    if shape == "cylinder":
        radius, height = _vector(item["size"], 2, "radius/height", positive=True)
        model = trimesh.creation.cylinder(radius=radius, height=height, sections=16)
    elif shape == "box":
        size = _vector(item["size"], 3, "box dimensions", positive=True)
        model, height = trimesh.creation.box(extents=size), size[2]
    elif shape == "stairs":
        size = _vector(item["size"], 3, "stair dimensions", positive=True)
        steps = item["steps"]
        if type(steps) is not int or not 1 <= steps <= 32:
            raise ValueError("stairs: steps must be an integer from 1 to 32")
        return _stairs(*size, steps)
    else:
        raise ValueError(f"Unknown director-blockout primitive: {shape}")
    model.apply_translation([0, 0, height/2])
    return model


def build_scene(layout):
    if not isinstance(layout, dict) or layout.get("format") != "director-blockout/v1" or not layout.get("groups"):
        raise ValueError("Expected director-blockout/v1 with non-empty groups")
    shades = {"floor": 102, "mass": 155, "landmark": 191}
    materials = {key: PBRMaterial(name="Clay_" + key, baseColorFactor=[v, v, v, 255],
                                  metallicFactor=0., roughnessFactor=1.) for key, v in shades.items()}
    scene = trimesh.Scene()
    axes = np.eye(4)
    axes[:3, :3] = TO_GLTF
    root = "Director_Blockout"
    scene.graph.update(frame_to=root, matrix=axes)
    names = {root, scene.graph.base_frame}

    def claim(name):
        if not isinstance(name, str) or not name.strip() or name in names:
            raise ValueError(f"Duplicate or empty scene node name: {name!r}")
        names.add(name)
        return name

    for group in layout["groups"]:
        parent = claim(group["name"])
        if not group.get("parts"):
            raise ValueError(f"Empty group: {parent}")
        scene.graph.update(frame_from=root, frame_to=parent, matrix=_placement(group))
        for item in group["parts"]:
            node = claim(parent + "/" + item["name"])
            model = _primitive(item)
            key = item.get("clay", group.get("clay", "mass"))
            if key not in materials:
                raise ValueError(f"Unknown clay: {key}")
            model.visual = trimesh.visual.TextureVisuals(material=materials[key])
            scene.add_geometry(model, node_name=node, geom_name=node, parent_node_name=parent,
                               transform=_placement(item))
    return scene


def export_layout(layout_path, output):
    layout = yaml.safe_load(Path(layout_path).read_text(encoding="utf-8"))
    scene = build_scene(layout)
    data = export_glb(scene, include_normals=False)
    # Validate the actual GLB payload, including the hierarchy and absence of scan attributes.
    header_size = int.from_bytes(data[12:16], "little")
    tree = json.loads(data[20:20+header_size])
    if any(k in tree for k in ("images", "textures")) or any(
            set(p["attributes"]) != {"POSITION"} for m in tree["meshes"] for p in m["primitives"]):
        raise ValueError("Blockout unexpectedly contains textures or vertex attributes")
    from io import BytesIO
    saved = trimesh.load_scene(BytesIO(data), file_type="glb", process=False)
    if set(scene.graph.nodes_geometry) != set(saved.graph.nodes_geometry):
        raise ValueError("GLB lost blockout nodes")
    for node in scene.graph.nodes_geometry:
        pose, geom = scene.graph[node]
        read_pose, read_geom = saved.graph[node]
        original, read = scene.geometry[geom], saved.geometry[read_geom]
        if (not np.allclose(pose, read_pose) or not np.allclose(original.vertices, read.vertices)
                or not np.array_equal(original.faces, read.faces)
                or scene.graph.transforms.parents[node] != saved.graph.transforms.parents[node]):
            raise ValueError(f"Blockout GLB failed read-back at {node}")
    output = Path(output)
    if output.suffix.lower() != ".glb":
        raise ValueError("Blockout destination must be a new .glb file")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("xb") as stream:
        stream.write(data)
    return len(scene.graph.nodes_geometry), sum(len(g.faces) for g in scene.geometry.values())
