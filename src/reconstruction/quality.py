"""Geometry metrics against a verified, complete static reference (never a fusion input)."""

import hashlib
from pathlib import Path

import numpy as np
import open3d as o3d


def sha256(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def fixture_mesh(rectangles):
    """Triangulate exactly the finite static quads used by the RGB-D renderer."""
    vertices, faces = [], []
    for low, high in rectangles:
        lo, hi = np.asarray(low, dtype=float), np.asarray(high, dtype=float)
        axes = np.flatnonzero(hi != lo)
        if len(axes) != 2:
            raise ValueError("Expected a rectangular renderer surface")
        a, b = np.eye(3)[axes] * (hi - lo)
        n = len(vertices)
        vertices.extend([lo, lo + a, hi, lo + b])
        faces.extend([[n, n+1, n+2], [n, n+2, n+3]])
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector3iVector(faces))


def ground_truth(reader, path=None, evidence=None):
    if path is not None:
        if not (evidence or "").strip():
            raise ValueError("--gt-mesh requires --gt-evidence confirming full static geometry in the same metric ENU world")
        mesh = o3d.io.read_triangle_mesh(str(path))
        surface(mesh)  # fail before running reconstruction
        return mesh, dict(status="available", source="explicit complete static reference", path=str(path.resolve()),
                          sha256=sha256(path), evidence=evidence.strip(), alignment="as supplied; no ICP or scaling")
    if evidence is not None:
        raise ValueError("--gt-evidence requires --gt-mesh")
    if reader.manifest.get("synthetic") is True and reader.config.get("synthetic_fixture") is True:
        from src.fixtures.sequence import FIXTURE, STATIC
        if (reader.manifest.get("fixture_id") == FIXTURE
                and reader.config["reconstruction"].get("fixture_id") == FIXTURE):
            return fixture_mesh(STATIC), dict(status="available", source=FIXTURE,
                                             evidence="src/fixtures/sequence.py: STATIC; all renderer static surfaces, "
                                                      "including unseen regions; excludes the moving actor",
                                             alignment="native fixture ENU metres; no ICP or scaling",
                                             rectangles_enu_m=STATIC)
    return None, dict(status="unavailable", reason="No verified complete, aligned static geometry; GT metrics not computed.")


def surface(mesh):
    vertices, faces = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    if (not len(vertices) or not len(faces) or not np.isfinite(vertices).all()
            or faces.min() < 0 or faces.max() >= len(vertices)):
        raise ValueError("Expected a nonempty finite triangle surface")
    triangles = vertices[faces]
    cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(cross, axis=1)
    if not np.isfinite(lengths).all() or np.any(lengths <= 0):
        raise ValueError("Triangle surface contains degenerate or nonfinite faces")
    return triangles, lengths * .5, cross / lengths[:, None]


def _sample(parts, count, seed):
    triangles, areas, normals = parts
    rng = np.random.default_rng(seed)
    ids = rng.choice(len(areas), count, p=areas / areas.sum())
    u, v = np.sqrt(rng.random(count)), rng.random(count)
    w = np.column_stack([1 - u, u * (1 - v), u * v])
    return (w[:, :, None] * triangles[ids]).sum(1).astype(np.float32), normals[ids]


def ray_scene(mesh):
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    return scene


def distribution(values):
    return dict(samples=len(values), mean_m=float(np.mean(values)), rmse_m=float(np.sqrt(np.mean(values**2))),
                p95_m=float(np.quantile(values, .95)), max_m=float(np.max(values)))


def _closest(scene, pts):
    # Bounded query scratch space for clouds larger than the mesh sample budget.
    for start in range(0, len(pts), 65536):
        xyz = pts[start:start+65536]
        out = scene.compute_closest_points(o3d.core.Tensor(xyz, dtype=o3d.core.Dtype.Float32))
        yield np.linalg.norm(out["points"].numpy() - xyz, axis=1), out["primitive_ids"].numpy()


def _knn(src, target):
    index = o3d.core.nns.NearestNeighborSearch(o3d.core.Tensor(target))
    index.knn_index()
    _, squared = index.knn_search(o3d.core.Tensor(src), 1)
    return float(np.sqrt(np.maximum(squared.numpy(), 0)).mean())


def evaluate(mesh, cloud, truth, *, samples=50000, tolerance_m=.08, seed=5):
    if samples < 1 or not np.isfinite(tolerance_m) or tolerance_m <= 0 or seed < 0:
        raise ValueError("Positive sample count/tolerance and nonnegative seed required")
    rec_parts, gt_parts = surface(mesh), surface(truth)
    rec, rec_normals = _sample(rec_parts, samples, seed)
    gt, gt_normals = _sample(gt_parts, samples, seed + 1)
    rec_scene, gt_scene = ray_scene(mesh), ray_scene(truth)
    distances = {}
    scores = {}
    for key, pts, normals, target, target_parts in (
        ("mesh_to_gt", rec, rec_normals, gt_scene, gt_parts),
        ("gt_to_mesh", gt, gt_normals, rec_scene, rec_parts),
    ):
        d, ids = (np.concatenate(parts) for parts in zip(*_closest(target, pts)))
        distances[key] = d
        keep = d <= tolerance_m
        cos = np.abs(np.einsum("ij,ij->i", normals[keep], target_parts[2][ids[keep]]))
        scores[key] = dict(pairs=int(keep.sum()), mean_abs_cosine=float(np.clip(cos, 0, 1).mean()) if len(cos) else None)
    d_cloud = np.concatenate([d for d, _ in _closest(gt_scene, np.asarray(cloud.points, dtype=np.float32))])
    ab, ba = _knn(rec, gt), _knn(gt, rec)
    normals = [score["mean_abs_cosine"] for score in scores.values()]
    within = int((distances["gt_to_mesh"] <= tolerance_m).sum())
    return dict(
        area_uniform_samples_per_mesh=samples, generator="NumPy PCG64 (recon seed, GT seed+1)", seed=seed,
        tolerance_m=tolerance_m,
        chamfer_l1_m=dict(symmetric_mean=(ab+ba)/2, mesh_to_gt_mean=ab, gt_to_mesh_mean=ba),
        point_to_surface={**{key: distribution(d) for key, d in distances.items()},
                          "cloud_to_gt": distribution(d_cloud)},
        mesh_coverage=dict(fraction=within/samples, within_tolerance=within, samples=samples,
                           reference_area_m2=float(gt_parts[1].sum()), scope="complete GT area, including unseen surfaces"),
        normal_consistency=dict(symmetric_mean=float(np.mean(normals)) if None not in normals else None,
                                **scores, scope="absolute face-normal dot product at closest points within tolerance"),
    )
