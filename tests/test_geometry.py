import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np
import open3d as o3d
import pytest

from src.dataset.session import SessionReader
from src.fixtures.calibration import build
from src.reconstruction.geometry import axes_matrix, map_normals, sample_registered, unproject, world_from_camera
from src.reconstruction.session_cloud import reconstruct, verify_profile


ROOT = Path(__file__).resolve().parents[1]
SCHEMA = ROOT / "configs/calibration.yaml"


@pytest.fixture(scope="module")
def fixture(tmp_path_factory):
    root = tmp_path_factory.mktemp("calibration")
    build(root)
    return root


def test_skew_half_centers_and_masks():
    z = np.array([[1., 0., np.nan, np.inf], [2., 3., -1., 1.5], [4., 2., 2., 100.]])
    valid = np.ones(z.shape, bool)
    valid[1, 1] = False
    K = np.array([[2., .4, 1.5], [0., 4., .5], [0., 0., 1.]])
    result = unproject(z, valid, K, center=.5, z_min=1, z_max=2)
    np.testing.assert_array_equal(result.u, [0, 0, 3, 1, 2])
    np.testing.assert_array_equal(result.v, [0, 1, 1, 2, 2])
    np.testing.assert_allclose(result.points[1], [-1.1, .5, 2.])
    assert result.stats == dict(pixels=12, masked=1, nonfinite=2, nonpositive=2, outside_range=2,
                                skipped_stride=0, vertices=5)
    stride = unproject(z, valid, K, center=.5, z_min=1, z_max=2, stride=2)
    assert stride.stats["vertices"] == 2 and stride.stats["skipped_stride"] == 3
    with pytest.raises(ValueError, match="No positive"):
        unproject(z, valid, K, center=.5, z_min=120)


@pytest.mark.parametrize("direction", ["camera_to_world", "world_to_camera"])
@pytest.mark.parametrize("storage", ["column_major", "row_major"])
@pytest.mark.parametrize("vectors", ["row", "column"])
def test_matrix_conventions_against_known_landmark(storage, direction, vectors):
    # 90 degrees about Z, camera center (2,3,4)m; local (1,2,3) -> world (0,4,7).
    c2w = np.array([[0, -1, 0, 200], [1, 0, 0, 300], [0, 0, 1, 400], [0, 0, 0, 1]], float)
    native = np.linalg.inv(c2w) if direction == "world_to_camera" else c2w
    flat = (native.T if vectors == "row" else native).ravel(order="C" if storage == "row_major" else "F")
    profile = dict(representation="matrix", direction=direction, storage=storage, vectors=vectors,
                   translation_to_m=.01)
    T = world_from_camera(flat, profile, np.eye(4), np.eye(4))
    np.testing.assert_allclose(T @ [1, 2, 3, 1], [0, 4, 7, 1])
    with pytest.raises(ValueError):
        world_from_camera(flat * 2, profile, np.eye(4), np.eye(4))


def test_euler_product_and_signs():
    opts = dict(representation="euler_translation", angle_unit="degrees", angle_signs=[1, -1, 1],
                rotation_product="zxy", direction="camera_to_world", translation_to_m=.01)
    T = world_from_camera(([100, 0, 0], [90, -90, 0]), opts, np.eye(4), np.eye(4))
    np.testing.assert_allclose(T @ [0, 0, 2, 1], [3, 0, 0, 1], atol=1e-12)
    with pytest.raises(ValueError, match="handedness"):
        axes_matrix(["+x", "+z", "+y"], "right")


def test_registered_color_and_invalid_normals():
    cloud = unproject(np.ones((2, 3)), np.ones((2, 3), bool), np.eye(3), center=0)
    image = np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3)
    np.testing.assert_array_equal(sample_registered(image, cloud, (2, 3), "coextensive_pixel_edges"),
                                  image[1::2, 1::2].reshape(-1, 3))
    with pytest.raises(ValueError, match="registration"):
        sample_registered(image, cloud, (2, 3), "same_raster")
    normal = dict(encoding="rgb8_unorm", space="native_world", channel_axes=["+x", "+y", "+z"],
                  channel_handedness="right", invalid_rgb=[[0, 0, 0]])
    assert map_normals(np.uint8([[0, 0, 0], [128, 128, 128]]), normal, *[np.eye(4)] * 3) == (None, None, 2)


def test_guard_relative_unreviewed_and_missing_pose(fixture):
    with SessionReader(fixture, schema=SCHEMA) as r:
        r.config["depth"]["metric"] = None
        with pytest.raises(ValueError, match="Relative depth"):
            reconstruct(r, 1)
    with SessionReader(fixture, schema=SCHEMA) as r:
        p = r.config["reconstruction"]
        p.pop("fixture_id")
        with pytest.raises(ValueError, match="SHA-256"):
            verify_profile(r)
    with SessionReader(fixture, schema=SCHEMA) as r:
        r.expected_frames = None
        with pytest.raises(ValueError, match="unique matrix pose"):
            reconstruct(r, 7)


def test_no_registration_no_fake_attributes(fixture):
    with SessionReader(fixture, schema=SCHEMA) as r:
        for key in ("rgb", "normals"):
            r.config["reconstruction"].pop(key)
        result = reconstruct(r, 1, z_max=2.5)
    assert len(result.camera) == 41 * 51
    assert result.colors is None and result.normal_world is None and result.rgb is not None


def test_cli_ply_physical_landmarks_and_orientation(fixture, tmp_path):
    dest = tmp_path / "output"
    subprocess.run([sys.executable, "-m", "scripts.reconstruct", "frame", "--session", str(fixture),
                    "--frame", "1", "--out", str(dest)], check=True, capture_output=True, cwd=ROOT)
    camera, world = (o3d.io.read_point_cloud(str(dest / f"{name}.ply")) for name in ("camera", "world"))
    assert camera.has_colors() and world.has_colors() and camera.has_normals() and world.has_normals()
    c, w = np.asarray(camera.points), np.asarray(world.points)
    np.testing.assert_allclose(w, np.column_stack((1.25 + c[:, 0], 2 + c[:, 2], 1.5 - c[:, 1])), atol=1e-12)
    # Constants from the independent design, not computed with reconstructed T.
    for u, v, d, rgb in ((40, 50, 2., [242, 105, 40]), (133, 84, 3., [40, 204, 210]), (83, 57, 4., None)):
        idx = (v - 9) * 192 + u  # nine sky rows removed
        expected_world = [1.25 + (u - 83) * d / 140, 2 + d, 1.5 - (v - 57) * d / 146]
        np.testing.assert_allclose(w[idx], expected_world, rtol=0, atol=.016)
        if rgb:
            np.testing.assert_allclose(np.asarray(camera.colors)[idx] * 255, rgb, atol=1)
    assert c[(50 - 9) * 192 + 40, 0] < 0 < c[(84 - 9) * 192 + 133, 0]
    np.testing.assert_allclose(np.asarray(world.normals)[0], [0, -1, 0], atol=.005)
    np.testing.assert_allclose(np.asarray(camera.normals)[0], [0, 0, -1], atol=.005)
    report = json.loads((dest / "report.json").read_text(encoding="utf-8"))
    assert len(c) == len(w) == 21312
    assert report["synthetic"] and report["counts"]["masked"] == 1728
    assert report["max_reprojection_error_px"] < 1e-10 and report["rotation_determinant"] == 1
    assert cv2.imread(str(dest / "review.png")) is not None
