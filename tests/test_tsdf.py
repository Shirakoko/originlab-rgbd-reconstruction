import csv
import json
from types import SimpleNamespace

import numpy as np
import open3d as o3d
import pytest
import yaml

from scripts.reconstruct import main
from src.fixtures.sequence import STATIC, build, camera
from src.reconstruction.tsdf import make_rgbd, pinhole
from src.visualization.review_frames import load_poses


def test_open3d_pixel_grid_and_float_metres():
    intr = SimpleNamespace(K=np.array([[120., 0, 73.5], [0, 130, 40.5], [0, 0, 1.]]), width=160, height=96)
    k = pinhole(intr, .5)
    assert k.get_principal_point() == (73, 40)
    intr.K[0, 1] = .01
    with pytest.raises(ValueError, match="zero-skew"):
        pinhole(intr, .5)
    f = SimpleNamespace(u=np.array([0, 2]), v=np.array([1, 1]), z=np.array([2., 3.]), rgb=None)
    rgbd = make_rgbd(f, (2, 3), float(np.nextafter(np.float32(3), np.float32(np.inf))))
    np.testing.assert_array_equal(np.asarray(rgbd.depth), [[0, 0, 0], [2, 0, 3]])


@pytest.fixture(scope="module")
def labelled(tmp_path_factory):
    root = tmp_path_factory.mktemp("annotated")
    build(root, instances=True, count=12)
    return root


@pytest.mark.parametrize("color", [True, False], ids=["instance-rgb", "temporal-no-rgb"])
def test_saved_mesh_in_world_metres_and_static_visibility(labelled, tmp_path, color):
    dest = tmp_path / "mesh"
    args = ["run", "--session", str(labelled), "--out", str(dest), "--start", "2", "--end", "12",
            "--no-view", "--tsdf", ".04", ".12", "--target-triangles", "6000", "--gt-samples", "1024"]
    if not color:
        cfg = yaml.safe_load((labelled / "reconstruction.yaml").read_text("utf-8"))
        del cfg["reconstruction"]["rgb"]
        cfg["dynamics"] = dict(source="temporal", evidence="exercise depth-only integration")
        schema = tmp_path / "depth-only.yaml"
        schema.write_text(yaml.safe_dump(cfg), encoding="utf-8")
        args += ["--schema", str(schema)]
    assert main(args) == 0
    assert main(args) == 2
    report, = json.loads((dest / "quality.json").read_text("utf-8"))["variants"]
    with (dest / report["files"]["frames"]).open() as file:
        rows = list(csv.DictReader(file))
    assert [int(row["frame"]) for row in rows] == list(range(2, 12))
    poses = load_poses(dest / report["files"]["trajectory"], 2, 12)
    for i, pose in enumerate(poses, 2):
        np.testing.assert_allclose(np.linalg.inv(pose) @ camera(i)[0], np.eye(4), atol=1e-12)
    assert report["counts"]["annotated_dynamic" if color else "free_space_conflict"] > 0
    assert 0.90 < report["input_view_static_agreement"]["fraction"] <= 1
    assert report["integrated_frames"] == 10
    m = o3d.io.read_triangle_mesh(str(dest / report["files"]["mesh_ply"]))
    assert 0 < len(m.triangles) <= 6000
    assert len(m.triangles) < report["mesh"]["extraction_counts"]["marching_cubes"]["triangles"]
    assert m.has_vertex_normals() and m.has_vertex_colors() == color
    np.testing.assert_allclose(np.linalg.norm(m.vertex_normals, axis=1), 1., atol=1e-6)
    # Independent finite surfaces in renderer ENU, not the pipeline's own poses/raycaster.
    p = np.asarray(m.vertices)
    d = np.stack([np.linalg.norm(p - np.clip(p, lo, hi), axis=1) for lo, hi in STATIC])
    assert np.quantile(d.min(0), .95) < .08
    assert (d.min(1) < .035).all()
    if color:
        r, g, b = np.asarray(m.vertex_colors).T
        assert not ((r > .65) & (b-g > .09)).any()  # fixture actor's distinct magenta


def test_mesh_rejects_empty_and_unsafe_inputs(labelled, tmp_path):
    out = tmp_path / "invalid"
    base = ["run", "--session", str(labelled), "--out", str(out), "--no-view"]
    for flags in (["--count", "13"], ["--count", "2", "--tsdf", "0", ".12"],
                  ["--count", "2", "--tsdf", ".04", "nan"], ["--count", "2", "--min-depth", "11"],
                  ["--tsdf", ".04", ".12", "--tsdf", ".04", ".12"]):
        assert main(base + flags) == 2
        assert not out.exists()
