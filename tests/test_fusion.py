import csv
import json
from types import SimpleNamespace

import cv2
import numpy as np
import open3d as o3d
import pyarrow as pa
import pyarrow.parquet as pq
import pytest

from scripts.reconstruct import main
from src.dataset.session import FRAME_TABLE, SessionReader
from src.fixtures.sequence import STATIC, actor, build, camera
from src.reconstruction.dynamics import Dynamics, temporal_filter
from src.reconstruction.fusion import VoxelMap, finish_cloud, voxel_map
from src.reconstruction.geometry import transform_points
from src.reconstruction.settings import ReconstructionSettings
from src.reconstruction.static_frames import StaticSequence
from src.visualization.review_frames import load_poses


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


def test_both_outputs_share_a_single_decode_per_configuration(sequence, tmp_path, monkeypatch):
    root, labelled = sequence
    seen = []
    get = SessionReader.get_depth
    def observe(reader, index):
        seen.append(index)
        return get(reader, index)
    monkeypatch.setattr(SessionReader, "get_depth", observe)
    dest = tmp_path / "output"
    args = ["run", "--start", "2", "--count", "10", "--session", str(root), "--out", str(dest), "--no-view",
            "--tsdf", ".04", ".12", "--tsdf", ".08", ".24", "--gt-samples", "1024"]
    assert main(args) == 0
    assert seen == list(range(2, 12)) * 2
    report = json.loads((dest / "quality.json").read_text("utf-8"))
    for v in report["variants"]:
        files = {k: dest / p for k, p in v["files"].items()}
        cloud = o3d.io.read_point_cloud(str(files["cloud_ply"]))
        p = np.asarray(cloud.points)
        d = np.stack([np.linalg.norm(p - np.clip(p, lo, hi), axis=1) for lo, hi in STATIC]).min(0)
        assert np.quantile(d, .95) < .035
        np.testing.assert_allclose(load_poses(files["trajectory"], 2, 12), np.stack([camera(i)[0] for i in range(2, 12)]),
                                   rtol=0, atol=1e-12)
        if labelled:
            r, g, b = np.asarray(cloud.colors).T
            assert not ((r > .65) & (b - g > .09)).any()
            assert (d <= .08).all()
            with files["objects"].open(newline="", encoding="utf-8") as stream:
                tracks = list(csv.DictReader(stream))
            assert [(int(row["frame"]), int(row["object_id"])) for row in tracks] == [(i, 5) for i in range(2, 12)]
            for i, row in enumerate(tracks, 2):
                position = [float(row[k]) for k in ("east_m", "north_m", "up_m")]
                assert np.linalg.norm(position - np.mean(actor(i), axis=0)) < .04
        else:
            assert (d > .08).mean() < .025 and "objects" not in files
        c, stats = v["counts"], v["point_cloud"]
        assert c["static_input"] > stats["occupied_voxels"] > stats["points"] > 0
        assert stats["sor_removed"] == stats["occupied_voxels"] - stats["points"]
        assert sum(c.get(k, 0) for k in ("annotated_dynamic", "unknown_label", "free_space_conflict", "unconfirmed", "static_input")) == c["vertices"]
        assert cv2.imread(str(files["preview"])).shape[:2] == (679, 1118)
    assert main(args) == 2  # no overwrite
    assert main(["run", "--no-view", "--session", str(root), "--end", "15", "--out", str(tmp_path / "oops")]) == 2
    assert not (tmp_path / "oops").exists()


def test_missing_duplicate_poses_fail_before_export(tmp_path):
    root = tmp_path / "session"
    build(root, count=5)
    file = root / FRAME_TABLE
    rows = pq.read_table(file).to_pylist()
    pq.write_table(pa.Table.from_pylist([rows[0], rows[1], rows[1], rows[3], rows[4]]), file)
    with SessionReader(root, schema=root / "reconstruction.yaml") as r:
        for start, stop in [(0, 5), (2, 5)]:
            with pytest.raises(ValueError, match="No unique matrix pose"):
                StaticSequence(r, start, stop, ReconstructionSettings(offsets=(1,)))


def test_refuse_unreviewed_sources_and_empty_static_map(sequence, tmp_path):
    root, _ = sequence
    with SessionReader(root, schema=root / "reconstruction.yaml") as r:
        spec = r.config.pop("dynamics")
        with pytest.raises(ValueError, match="Review available"):
            StaticSequence(r, 0, 5, ReconstructionSettings())
        r.config["dynamics"] = spec
        opt = ReconstructionSettings(min_depth=10., max_depth=12.)
        seq = StaticSequence(r, 0, 5, opt)
        voxels = voxel_map(seq, opt)
        for frame in seq:
            voxels.add(frame.world, frame.rgb)
        with pytest.raises(ValueError, match="occupied static voxels"):
            finish_cloud(voxels, opt)
