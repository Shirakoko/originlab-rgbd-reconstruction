import json
from pathlib import Path

import numpy as np
import pytest
import trimesh
import yaml

from src.reconstruction.blockout import build_scene, export_layout


LAYOUT = Path(__file__).resolve().parents[1] / "configs/director-example.yaml"


def test_director_export(tmp_path):
    target = tmp_path / "stage.glb"
    assert export_layout(LAYOUT, target) == (6, 12*3 + 36 + 64*2)
    blob = target.read_bytes()
    doc = json.loads(blob[20:20 + int.from_bytes(blob[12:16], "little")])
    assert not ({"textures", "images"} & doc.keys())
    assert all(set(p["attributes"]) == {"POSITION"} for m in doc["meshes"] for p in m["primitives"])
    for mat in doc["materials"]:
        pbr = mat["pbrMetallicRoughness"]
        assert len(set(pbr["baseColorFactor"][:3])) == 1
        assert (pbr["metallicFactor"], pbr["roughnessFactor"]) == (0, 1)
    scene = trimesh.load_scene(target, process=False)
    t, name = scene.graph["Hero_table/Top"]
    assert scene.graph.transforms.parents["Hero_table/Top"] == "Hero_table"
    assert np.allclose(t[:3, 3], [-3, .95, 2])  # east, up, -north
    assert all(m.is_watertight and m.is_winding_consistent and m.volume > 0 for m in scene.geometry.values())
    with pytest.raises(FileExistsError):
        export_layout(LAYOUT, target)
    assert target.read_bytes() == blob


def test_flight_profile_and_placement():
    scene = build_scene(yaml.safe_load(LAYOUT.read_text()))
    t, name = scene.graph["Platform/Steps"]
    mesh = scene.geometry[name]
    assert mesh.volume == pytest.approx(1.5*3*1.2 * (1+1/4)/2)
    assert np.all(mesh.area_faces > 0)
    # Flight leads north to meet the +1.2 m deck; the approach is at its south edge.
    assert np.allclose((t @ [.75, 0, 1.2, 1])[:3], [0, 1.2, -1])
    assert np.allclose((t @ [-.75, 0, 0, 1])[:3], [0, 0, .5])


@pytest.mark.parametrize("patch", [{"shape": "scan"}, {"size": [0, 1, 1]}, {"steps": 0},
                                   {"yaw": float("nan")}, {"clay": "albedo"}])
def test_invalid_stage_input(patch):
    layout = yaml.safe_load(LAYOUT.read_text())
    layout["groups"][1]["parts"][1].update(patch)
    with pytest.raises(ValueError):
        build_scene(layout)
