import json
from types import SimpleNamespace

import numpy as np
import open3d as o3d
import pytest
import trimesh
import yaml

from scripts import reconstruct
from scripts.reconstruct import main
from src.dataset.session import SESSION, CONTRACT, WORLD
from src.fixtures.sequence import build as build_fixture
from src.reconstruction.quality import evaluate, fixture_mesh, ground_truth, ray_scene, sha256
from src.visualization.review_frames import cast_depth, load_poses, local_rays, residual_image


def test_analytic_geometry_and_missing_reference(tmp_path):
    flat = fixture_mesh([([0, 0, 0], [1, 1, 0])])
    offset = fixture_mesh([([0, 0, .04], [1, 1, .04])])
    cloud = o3d.geometry.PointCloud(offset.vertices)
    r = evaluate(offset, cloud, flat, samples=2048, tolerance_m=.05)
    assert r == evaluate(offset, cloud, flat, samples=2048, tolerance_m=.05)
    assert .04 <= r["chamfer_l1_m"]["symmetric_mean"] < .05
    assert r["mesh_coverage"]["fraction"] == 1.
    assert r["normal_consistency"]["symmetric_mean"] == pytest.approx(1.)
    assert r["point_to_surface"]["mesh_to_gt"]["p95_m"] == pytest.approx(.04)
    assert r["point_to_surface"]["cloud_to_gt"]["rmse_m"] == pytest.approx(.04)
    r = evaluate(offset, cloud, flat, samples=512, tolerance_m=.03)
    assert r["mesh_coverage"]["fraction"] == 0.
    assert r["normal_consistency"]["symmetric_mean"] is None
    reader = SimpleNamespace(manifest={}, config={})
    assert ground_truth(reader)[0] is None
    with pytest.raises(ValueError, match="gt-evidence"):
        ground_truth(reader, tmp_path / "unknown.ply")


def test_cast_uses_axial_z_and_residual_has_distinct_miss():
    intr = SimpleNamespace(width=3, height=2, K=np.array([[2, 0, .5], [0, 2, .5], [0, 0, 1.]]))
    mesh = fixture_mesh([([-20, -20, 6], [20, 20, 6])])
    pose = np.eye(4)
    pose[2, 3] = 1.
    rays = local_rays(intr, .5)
    assert rays[0, 0].tolist() == [0, 0, 1]
    np.testing.assert_allclose(cast_depth(ray_scene(mesh), rays, pose), 5.)
    img = residual_image(np.ones((1, 4)), np.array([[.5, 1.5, np.inf, np.inf]]),
                         np.array([[True, True, True, False]]), np.array([[True, True, False, False]]), .08)
    assert img.tolist() == [[[46, 108, 224], [224, 86, 32], [190, 65, 180], [0, 0, 0]]]


@pytest.mark.parametrize("has_truth", [True, False], ids=["full-fixture-gt", "no-gt"])
def test_review_end_to_end(tmp_path, has_truth):
    session, out = tmp_path / "session", tmp_path / "review"
    build_fixture(session, instances=True, count=8)
    if not has_truth:
        # Exercise a reviewed generic session, not the synthetic reference shortcut.
        manifest = session / SESSION
        value = json.loads(manifest.read_text("utf-8"))
        value.pop("fixture_id")
        value.pop("synthetic")
        manifest.write_text(json.dumps(value), encoding="utf-8")
        schema = session / "reconstruction.yaml"
        value = yaml.safe_load(schema.read_text("utf-8"))
        value.pop("synthetic_fixture")
        value["reconstruction"].pop("fixture_id")
        value["reconstruction"]["binding_sha256"] = {p: sha256(session / p) for p in (SESSION, CONTRACT, WORLD)}
        schema.write_text(yaml.safe_dump(value), encoding="utf-8")
    args = ["run", "--session", str(session), "--out", str(out), "--start", "2", "--no-view",
            "--tsdf", ".06", ".18", "--target-triangles", "2500", "--gt-samples", "1500"]
    if has_truth:
        args += ["--tsdf", ".08", ".24"]
    assert main(args) == 0
    report = json.loads((out / "quality.json").read_text("utf-8"))
    assert report["format_version"] == 2
    assert report["frame_range_half_open"] == [2, 8]
    assert report["session"]["path"] == "../session"
    assert "instances/000002.png" in report["session"]["source_sha256"]
    assert (report["ground_truth"]["status"] == "available") == has_truth
    assert (out / "reference_static.ply").is_file() == has_truth
    assert len(report["variants"]) == (2 if has_truth else 1)
    for v in report["variants"]:
        assert ("geometry_metrics" in v) == has_truth
        assert v["input_view_static_agreement"]["fraction"] > .8
        assert load_poses(out / v["files"]["trajectory"], 2, 8).shape == (6, 4, 4)
        assert all((out / file).is_file() for file in v["files"].values())
        assert {str((out / file).parent) for file in v["files"].values()} == {str(out / v["id"])}
        cloud, = trimesh.load_scene(out / v["files"]["cloud_glb"], process=False).geometry.values()
        mesh, = trimesh.load_scene(out / v["files"]["mesh_glb"], process=False).geometry.values()
        assert len(cloud.vertices) == v["point_cloud"]["points"]
        assert len(mesh.faces) == v["mesh"]["triangles"]
    assert main(args) == 2  # no completed package is overwritten


def test_run_opens_result_and_view_reuses_it(tmp_path, monkeypatch):
    session, dest = tmp_path / "input", tmp_path / "output"
    build_fixture(session, instances=True, count=5)
    opened = []

    def viewer(path, variant=None, frame=None):
        assert (path / "quality.json").is_file()
        opened.append((path, variant, frame))

    monkeypatch.setattr(reconstruct, "show_result", viewer)
    args = ["--session", str(session), "--out", str(dest), "--tsdf", ".08", ".24", "--gt-samples", "500"]
    assert main(["run", *args]) == 0
    assert main(["view", str(dest), "--variant", "v0.08_t0.24", "--frame", "3"]) == 0
    assert opened == [(dest, None, None), (dest, "v0.08_t0.24", 3)]
    with pytest.raises(SystemExit) as exc:
        main(["mesh"])
    assert exc.value.code == 2


def test_default_result_does_not_overwrite(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    session = tmp_path / "sample"
    first = reconstruct.default_result(session)
    assert first.as_posix() == "outputs/reconstruction/sample"
    first.mkdir(parents=True)
    (first / "quality.json").touch()
    assert reconstruct.default_result(session).as_posix() == "outputs/reconstruction/sample-2"
