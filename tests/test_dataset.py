import csv
import json
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from scripts.reconstruct import main
from src.dataset.audit import StreamAudit, audit
from src.dataset.session import VIDEO, SessionReader
from src.decoders.depth import decode_depth
from src.decoders.video import FrameTiming
from src.fixtures.decoder import DEPTH_H, DEPTH_W, N, RGB_H, RGB_W, build
from src.fixtures.media import ffmpeg

SCHEMA = Path(__file__).resolve().parents[1] / "configs/synthetic.yaml"


@pytest.fixture(scope="module")
def decoder_session(tmp_path_factory):
    return build(tmp_path_factory.mktemp("limited"))


@pytest.fixture(scope="module")
def damaged_session(tmp_path_factory):
    return build(tmp_path_factory.mktemp("damaged"), anomaly=True)


def test_log_formula_and_sentinel():
    source = np.array([[0, 16384, 32768, 65534, 65535]], dtype=np.uint16)
    decoded = decode_depth(source, 4000.0)
    q = source[0, :4].astype(np.float64) / 65535
    expected = (np.power(2.0, q * np.log2(4001.0)) - 1) / 4000
    np.testing.assert_allclose(decoded.relative[0, :4], expected, rtol=1e-6)
    assert decoded.valid.tolist() == [[True, True, True, True, False]]
    assert np.isnan(decoded.relative[0, 4])
    assert decoded.metric_cm is None
    np.testing.assert_allclose(decode_depth(source, 4000, 12.0).metric_cm[decoded.valid], expected * 12, rtol=1e-6)
    with pytest.raises(ValueError, match="K must be positive"):
        decode_depth(source, np.nan)
    with pytest.raises(ValueError, match="uint16"):
        decode_depth(source.astype(np.uint8), 4000)


@pytest.mark.parametrize("full_range", [False, True], ids=["limited", "full"])
def test_luma_against_reference_ffmpeg(decoder_session, full_range, tmp_path):
    root = build(tmp_path / "full", full_range=True) if full_range else decoder_session
    path = root / VIDEO["depth"]
    raw = ffmpeg("-f", "hevc", "-i", path, "-f", "rawvideo", "-pix_fmt", "gray16le", "-")
    reference = np.frombuffer(raw, dtype="<u2").reshape(N, DEPTH_H, DEPTH_W)
    with SessionReader(root, schema=SCHEMA) as reader:
        actual = np.stack([reader.get_depth(i).luma for i in range(N)])
        np.testing.assert_array_equal(actual, reference)
        assert (~reader.get_depth(0).valid).sum() == 8 * DEPTH_W
        assert float(reader.get_depth(0).relative[20, 0]) == pytest.approx(0.26, abs=0.003)
        assert [reader.get_depth(i).k for i in (0, N - 1)] == [4000, 2000]


def test_session_reader_and_ordinals(decoder_session):
    with SessionReader(decoder_session, schema=SCHEMA) as reader:
        latest, first = reader.get_frame(11), reader.get_frame(0)
        assert latest.index == 11 and latest.nominal_seconds == pytest.approx(11 / 60)
        assert latest.timings["rgb"].pts_seconds == pytest.approx(11 / 60)
        assert first.timings["rgb"].pts == 0 and first.timings["depth"].pts is None
        assert not np.array_equal(first.rgb, latest.rgb)
        assert latest.rgb.shape == latest.normal_rgb.shape == (RGB_H, RGB_W, 3)
        assert latest.depth.relative.shape == (DEPTH_H, DEPTH_W)
        assert reader.get_metadata()["normal"]["vector_decode"] is None
        np.testing.assert_array_equal(reader.get_rgb(0), first.rgb)
        np.testing.assert_array_equal(reader.get_normal(0), first.normal_rgb)
        intrinsics = reader.get_camera_intrinsics()
        assert (intrinsics.width, intrinsics.height) == (DEPTH_W, DEPTH_H)
        np.testing.assert_array_equal(intrinsics.K, [[98, 0, 56], [0, 98.2, 32], [0, 0, 1]])
        np.testing.assert_allclose(latest.pose.position, [2.75, np.sin(3.3), 1.77])
        assert len(reader.get_camera_samples(0)) == 2
        assert first.pose.qpc == reader.get_camera_samples(0)[1]["qpc"]
        with pytest.raises(IndexError):
            reader.get_rgb(N)


def test_audit_clean_session(decoder_session, tmp_path):
    with SessionReader(decoder_session, schema=SCHEMA) as reader:
        result = audit(reader, tmp_path / "timing.csv", depth_step=1)
    assert result["issues"] == []
    assert result["rgb_normal_pts_comparison"]["relative_pts_disagreements"] == 0
    assert result["raw_camera"]["samples"] == 2 * N
    assert result["depth_validation"]["pixels"] == N * DEPTH_W * DEPTH_H
    assert result["depth_validation"]["nonfinite_declared_valid"] == 0
    assert result["streams"]["depth"]["missing_pts"] == N
    with (tmp_path / "timing.csv").open(newline="") as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == N
    assert rows[5]["depth_pts"] == "" and rows[5]["depth_ordinal"] == "5"


def test_audit_catches_missing_frames_and_pose(damaged_session, tmp_path):
    with SessionReader(damaged_session, schema=SCHEMA) as reader:
        result = audit(reader, tmp_path / "timing.csv", depth_step=1)
        assert reader.get_camera_pose(3) is None
        with pytest.raises(ValueError, match="non-unique frame 4"):
            reader.get_depth(4)
    assert result["streams"]["normal"]["frames"] == N - 1
    assert result["pose_unavailable_frames"] == 1
    assert result["depth_meta"]["first_missing_or_ambiguous_ids"] == [2, 4]
    assert result["depth_meta"]["duplicate_ids"] == 1
    assert result["depth_validation"]["invalid_transform_rows"] == 1
    assert len(result["issues"]) == 4


def test_invalid_intrinsics_are_reported(decoder_session, tmp_path):
    broken = yaml.safe_load(SCHEMA.read_text(encoding="utf-8"))
    broken["depth"]["intrinsics"]["cx"] = ["unmapped"]
    schema = tmp_path / "schema.yaml"
    schema.write_text(yaml.safe_dump(broken), encoding="utf-8")
    with SessionReader(decoder_session, schema=schema) as reader:
        result = audit(reader, tmp_path / "timing.csv")
    assert result["intrinsics"] is None
    assert "Intrinsics unavailable" in result["issues"][0]


def test_pts_gap_and_repeated_pts_are_detected():
    sample = SimpleNamespace(width=192, height=108, format=SimpleNamespace(name="yuv420p"), color_range=1)
    audit_stream = StreamAudit()
    for index, pts in enumerate([0, 100, 300, 300]):
        audit_stream.add(FrameTiming(index, pts, Fraction(1, 6000), False), sample, Fraction(60))
    assert audit_stream.pts_off_grid == 1
    assert audit_stream.nonincreasing_pts == 1


def test_cli_exports_visuals_and_probe(decoder_session, tmp_path):
    assert main(["probe", str(decoder_session), "--output", str(tmp_path / "probe.json")]) == 0
    probe = json.loads((tmp_path / "probe.json").read_text(encoding="utf-8"))
    assert "fixture_pitch" in probe["tables/frames.parquet"]["schema"]
    assert probe["media"]["depth"]["first_frame"]["pixel_format"] == "yuv420p10le"
    assert main(["preview", str(decoder_session), "--out", str(tmp_path),
                 "--schema", str(SCHEMA), "--frames", "0", "4"]) == 0
    for image in ("frame_000004.png", "trajectory.png"):
        assert cv2.imread(str(tmp_path / image)) is not None
    frames = json.loads((tmp_path / "sample_frames.json").read_text(encoding="utf-8"))
    assert frames["synthetic_fixture"] is True
    assert frames["frames"][1]["timing"]["depth"]["pts"] is None
