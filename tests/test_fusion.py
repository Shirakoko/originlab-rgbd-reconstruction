import csv
import json
from types import SimpleNamespace

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pytest

from scripts.reconstruct import main
from src.dataset.session import FRAME_TABLE, SessionReader
from src.fixtures.sequence import build
from src.fixtures.validation import evaluate
from src.reconstruction.dynamics import Dynamics, temporal_filter
from src.reconstruction.fusion import Settings, VoxelMap, fuse
from src.reconstruction.geometry import transform_points


@pytest.fixture(scope="module", params=[False, True], ids=["temporal", "instances"])
def sequence(request, tmp_path_factory):
    root = tmp_path_factory.mktemp("rgbd")
    build(root, instances=request.param, count=14)
    return root, request.param


def test_visibility_support_conflict_occlusion_and_projection():
    # Reference camera translated + rotated 90 degrees. K has skew and half-centres.
    k = np.array([[2, .3, .5], [0, 3, .5], [0, 0, 1.]])
    t = np.array([[0, -1, 0, 2], [1, 0, 0, -3], [0, 0, 1, 1], [0, 0, 0, 1.]])
    uv = np.array([[u + .5, 1.5, 1.] for u in [0, 1, 2, 3, 4, 5, -1, 0]])
    pts = (uv @ np.linalg.inv(k).T) * np.array([2]*7 + [-2])[:, None]
    world = transform_points(pts, t)
    a = np.full((2, 6), np.nan)
    a[1] = [2, 2, 2, 1, np.nan, 1]
    b = np.full_like(a, np.nan)
    b[1] = [2, 1, 4, 1, 2, 1]
    refs = [(t, a), (t, b)]
    one, counts = temporal_filter(world, refs, k, .5, .02, 0, min_views=1)
    assert one.tolist() == [True, True, False, False, True, False, False, False]
    assert counts == {"free_space_conflict": 1, "unconfirmed": 4}
    two, _ = temporal_filter(world, refs, k, .5, .02, 0, min_views=2)
    assert np.flatnonzero(two).tolist() == [0]
    # Same-depth lateral motion filling the same pixels is indistinguishable.
    assert temporal_filter(world[:1], refs, k, .5, .02, 0)[0][0]


def test_voxel_merge_true_hit_weights_and_negative_world_cells():
    lower, upper = np.full(3, -5.), np.full(3, 5.)
    vm = VoxelMap(1., lower, upper, True, batch_points=1)
    for x, n, color in ((.01, 9, [200, 0, 0]), (.99, 1, [0, 100, 0]),
                        (-.1, 3, [0, 0, 150]), (1.5, 3, [150, 150, 150])):
        vm.add(np.tile([x, 0, 0], (n, 1)), np.tile(color, (n, 1)))
    cloud = vm.finish()
    xyz, rgb = np.asarray(cloud.points), np.asarray(cloud.colors) * 255
    order = np.argsort(xyz[:, 0])
    np.testing.assert_allclose(xyz[order, 0], [-.1, .108, 1.5])
    np.testing.assert_allclose(rgb[order], [[0, 0, 150], [180, 10, 0], [150, 150, 150]])


def test_instance_labels_and_missing_mask_fail_closed(tmp_path):
    spec = dict(source="instance_masks", evidence="fixture", pattern="{frame}.png", static_ids=[0], dynamic_ids=[15])
    r = SimpleNamespace(config=dict(dynamics=spec), root=tmp_path)
    gate = Dynamics(r)
    p = SimpleNamespace(u=np.arange(3), v=np.zeros(3, int))
    world = np.arange(9).reshape(3, 3)
    cv2.imwrite(str(tmp_path / "2.png"), np.uint16([[0, 15, 512]]))
    mask, counts, tracks = gate.annotated_filter(2, .5, p, world, (1, 3))
    assert mask.tolist() == [True, False, False]
    assert counts == {"annotated_dynamic": 1, "unknown_label": 1}
    assert tracks[0]["object_id"] == 15 and tracks[0]["north_m"] == 4
    with pytest.raises(ValueError, match="Missing instance mask"):
        gate.annotated_filter(3, .6, p, world, (1, 3))
    with pytest.raises(ValueError, match="depth-sized"):
        gate.annotated_filter(2, .5, p, world, (3, 1))
    spec["static_ids"] = [15]
    with pytest.raises(ValueError, match="disjoint"):
        Dynamics(r)


def test_annotated_motion_boxes_and_invisible_tracks(tmp_path):
    box = dict(id=9, min_enu_m=[0, 0, 0], max_enu_m=[2, 2, 2])
    lines = [dict(frame=2, objects=[box, dict(id=8, min_enu_m=[9, 9, 9], max_enu_m=[10, 10, 10])]),
             dict(frame=3, objects=[])]
    (tmp_path / "moving.jsonl").write_text("\n".join(map(json.dumps, lines)), encoding="utf-8")
    spec = dict(source="world_aabbs", evidence="all moving actors per frame, reviewed world ENU metre bounds", path="moving.jsonl")
    gate = Dynamics(SimpleNamespace(config=dict(dynamics=spec), root=tmp_path))
    world = np.array([[2, 0, 1], [0, 1, .9], [1, 1, 3]])
    keep, reasons, tracks = gate.annotated_filter(2, 1, None, world, None)
    assert keep.tolist() == [False, False, True] and reasons["annotated_dynamic"] == 2
    assert [(t["object_id"], t["east_m"], t["sampled_points"]) for t in tracks] == [(9, 1, 2), (8, 9.5, 0)]
    assert gate.annotated_filter(3, 1.5, None, world, None)[0].all()
    with pytest.raises(ValueError, match="No unique"):
        gate.annotated_filter(4, 2, None, world, None)


def test_cli_nested_ranges_are_independent(sequence, tmp_path, monkeypatch):
    root, labelled = sequence
    seen = []
    get = SessionReader.get_depth
    def observe(reader, index):
        seen.append(index)
        return get(reader, index)
    monkeypatch.setattr(SessionReader, "get_depth", observe)
    dest = tmp_path / "output"
    args = ["compare", "--start", "2", "--counts", "6", "10", "--session", str(root), "--out", str(dest), "--stride", "2"]
    assert main(args) == 0
    assert seen == list(range(2, 8)) + list(range(2, 12))
    for n in (6, 10):
        out = dest / f"frames_{n:03}"
        result = evaluate(out)
        assert result["p95_to_static_surface_m"] < .035
        assert result["max_camera_center_error_m"] < 1e-12 and result["max_camera_angle_error_deg"] < .00001
        assert min(result["static_surface_cells_10cm"]) > 0
        if labelled:
            assert result["actor_colored_vertices"] == result["vertices_over_8cm"] == 0
            assert result["visible_centroid_vs_actor_center_max_m"] < .04
        else:
            assert result["fraction_over_8cm"] < .025 and not (out / "objects.csv").exists()
        report = json.loads((out / "report.json").read_text())
        c = report["counts"]
        assert c["static_input"] > c["occupied_voxels"] > c["final_points"] > 0
        assert c["sor_removed"] == c["occupied_voxels"] - c["final_points"]
        assert sum(c.get(k, 0) for k in ("annotated_dynamic", "unknown_label", "free_space_conflict", "unconfirmed", "static_input")) == c["vertices"]
    with (dest / "comparison.csv").open() as f:
        assert [int(row["frames"]) for row in csv.DictReader(f)] == [6, 10]
    assert cv2.imread(str(dest / "comparison.png")).shape[:2] == (514, 720)
    assert main(args) == 2  # no overwrite
    assert main(["fuse", "--session", str(root), "--end", "15", "--out", str(tmp_path / "oops")]) == 2
    assert not (tmp_path / "oops").exists()


def test_missing_duplicate_poses_fail_before_export(tmp_path):
    root = tmp_path / "session"
    build(root, count=5)
    file = root / FRAME_TABLE
    rows = pq.read_table(file).to_pylist()
    pq.write_table(pa.Table.from_pylist([rows[0], rows[1], rows[1], rows[3], rows[4]]), file)
    dest = tmp_path / "out"
    with SessionReader(root, schema=root / "reconstruction.yaml") as r:
        for start, stop in [(0, 5), (2, 5)]:
            with pytest.raises(ValueError, match="No unique matrix pose"):
                fuse(r, start, stop, dest, Settings(offsets=(1,)))
    assert not dest.exists()


def test_refuse_unreviewed_sources_and_empty_static_map(sequence, tmp_path):
    root, _ = sequence
    dest = tmp_path / "out"
    with SessionReader(root, schema=root / "reconstruction.yaml") as r:
        spec = r.config.pop("dynamics")
        with pytest.raises(ValueError, match="Review available"):
            fuse(r, 0, 5, dest)
        r.config["dynamics"] = spec
        with pytest.raises(ValueError, match="occupied static voxels"):
            fuse(r, 0, 5, dest, Settings(min_depth=10., max_depth=12.))
    assert not dest.exists()
