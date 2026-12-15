"""Reconstruct, export, and evaluate an RGB-D session from shared observations."""

from collections import Counter
import csv
from dataclasses import asdict
import json
import os
from pathlib import Path
import platform
import shutil
from time import perf_counter

import numpy as np
import open3d as o3d
import trimesh

from src.dataset.session import SessionReader, SESSION, CONTRACT, DEPTH_META, FRAME_TABLE, VIDEO, WORLD
from src.reconstruction.dynamics import Dynamics
from src.reconstruction.fusion import finish_cloud, voxel_map
from src.reconstruction.quality import evaluate, ground_truth, ray_scene, sha256
from src.reconstruction.review_export import write_glb
from src.reconstruction.session_cloud import verify_profile
from src.reconstruction.static_frames import StaticSequence
from src.reconstruction.tsdf import TSDF, collect_probes, input_agreement
from src.visualization.review_frames import contact_sheet

REPORT_VERSION = 2

LIMITATIONS = [
    "Input-view agreement uses admitted static samples from the fusion interval, not a held-out test.",
    "The per-frame residual preview includes moving objects before masking; a purple pixel has no mesh hit.",
    "TSDF reconstructs only observed surfaces; occlusions, image borders, and unseen/back-facing regions can leave holes.",
    "Depth quantization, calibration/pose errors, voxel smoothing and decimation can shift geometry; no pose optimization.",
    "PLY and GLB store vertex colours, not a texture atlas. SOR may remove sparse detail from the point cloud.",
    "Temporal filtering, when used instead of annotations, may leave slow/copanar motion or discard uncertain static pixels.",
]


def _relative(path, root):
    try:
        return Path(os.path.relpath(path.resolve(), root.resolve())).as_posix()
    except ValueError:  # a different Windows drive
        return path.resolve().as_posix()


def _markdown(report):
    info, truth = report["session"], report["ground_truth"]
    start, stop = report["frame_range_half_open"]
    lines = [
        "# Reconstruction quality report", "",
        f"- Session: `{info['name']}` ({'synthetic' if info['synthetic'] else 'not marked synthetic'})",
        f"- Frames: **[{start}, {stop})**, {info['fps']} fps; world: ENU metres.",
        f"- Ground truth: {truth.get('evidence', truth.get('reason'))}",
        f"- Total: {report['elapsed_s']:.2f} s (includes metrics, format checks and previews).",
        "- Artifacts and exact reconstruction settings: [quality.json](quality.json).", "",
        "| TSDF voxel / band | Cloud points | Mesh vertices / faces | Reconstruction (s) | Input-view agreement | Full-GT coverage |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for v in report["variants"]:
        gt = v.get("geometry_metrics")
        settings, mesh, agree, timing = v["settings"], v["mesh"], v["input_view_static_agreement"], v["timing_s"]
        pct = f"{agree['fraction']:.2%}" if agree["fraction"] is not None else "n/a"
        coverage = f"{gt['mesh_coverage']['fraction']:.2%}" if gt is not None else "n/a"
        lines.append(f"| [{settings['voxel_m']:g} / {settings['sdf_trunc_m']:g} m]({v['files']['preview']}) | "
                     f"{v['point_cloud']['points']:,} | {mesh['vertices']:,} / {mesh['triangles']:,} | "
                     f"{timing['reconstruction']:.2f} | {pct} | {coverage} |")
    if truth["status"] == "available":
        lines += ["", f"GT matching tolerance: {report['gt_tolerance_m']:g} m. Coverage includes reference surfaces "
                  "outside the reconstructed views; it is not the input-view agreement column.", "",
                  "| Configuration | Chamfer L1 (m) | Mesh → GT mean / P95 (m) | Cloud → GT P95 (m) | Normal consistency |",
                  "| --- | ---: | ---: | ---: | ---: |"]
        for v in report["variants"]:
            gt = v["geometry_metrics"]
            s = gt["point_to_surface"]
            normal = gt["normal_consistency"]["symmetric_mean"]
            n = f"{normal:.4f}" if normal is not None else "n/a"
            lines.append(f"| {v['id']} | {gt['chamfer_l1_m']['symmetric_mean']:.4f} | "
                         f"{s['mesh_to_gt']['mean_m']:.4f} / {s['mesh_to_gt']['p95_m']:.4f} | "
                         f"{s['cloud_to_gt']['p95_m']:.4f} | {n} |")
        lines += ["", "The symmetric Chamfer score also penalizes GT surfaces that were not reconstructed. "
                  "Mesh → GT distance measures only the surfaces that were produced."]
    lines += ["", "## Known limitations", "", *(f"- {item}" for item in report["limitations"]), ""]
    return "\n".join(lines)


def _source_hashes(reader, start, stop):
    standard = (SESSION, CONTRACT, WORLD, DEPTH_META, FRAME_TABLE, VIDEO["rgb"], VIDEO["depth"])
    names = [p for p in standard if (reader.root / p).is_file()]
    dynamics = Dynamics(reader)
    if dynamics.source == "instance_masks":
        names.extend(dynamics.spec["pattern"].format(frame=i) for i in range(start, stop))
    elif dynamics.source == "world_aabbs":
        names.append(dynamics.spec["path"])
    base = reader.root.resolve()
    hashes = {}
    for name in dict.fromkeys(names):
        relative, path = Path(name), (base / name).resolve()
        if relative.is_absolute() or not path.is_relative_to(base):
            raise ValueError(f"Source file must be within session: {name}")
        hashes[relative.as_posix()] = sha256(path)
    return hashes


def _save_csv(path, rows, fields=None):
    with path.open("x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields or list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _bounds(obj):
    lo, hi = obj.get_min_bound(), obj.get_max_bound()
    return dict(min=lo.tolist(), max=hi.tolist(), extent=(hi-lo).tolist())


def _variant(reader, start, stop, dest, opt, truth, samples, tolerance):
    begun = perf_counter()
    name = f"v{opt.voxel_m}_t{opt.sdf_trunc_m}"
    root = dest / name
    preview_ids = np.linspace(start, stop-1, min(3, stop-start), dtype=int)
    probe_ids = set(np.linspace(start, stop-1, min(7, stop-start), dtype=int))
    seq = StaticSequence(reader, start, stop, opt, preview_ids=preview_ids)
    voxels, tsdf = voxel_map(seq, opt), TSDF(seq, opt)
    frames, poses, tracks, probes, observations = [], [], [], [], {}
    totals = Counter()
    for frame in seq:
        voxels.add(frame.world, frame.rgb)
        tsdf.add(frame)
        totals.update(frame.stats)
        frames.append(dict(frame=frame.index, **frame.stats))
        t = frame.pose
        poses.append(dict(frame=frame.index, nominal_seconds=float(frame.index / reader.fps),
                          east_m=t[0, 3], north_m=t[1, 3], up_m=t[2, 3],
                          **{f"t{i}{j}": t[i, j] for i in range(4) for j in range(4)}))
        tracks.extend(frame.tracks)
        if frame.index in probe_ids:
            probes.append(collect_probes(frame))
        if frame.observation is not None:
            observations[frame.index] = frame.observation
    cloud, point_stats = finish_cloud(voxels, opt)
    mesh, mesh_counts = tsdf.finish()
    reconstructed = perf_counter()

    root.mkdir(parents=True)
    cloud_path, mesh_path = root / "points.ply", root / "mesh.ply"
    cloud_glb, mesh_glb = root / "points.glb", root / "mesh.glb"
    preview, trajectory, frame_csv = root / "preview.png", root / "trajectory.csv", root / "frames.csv"
    files = dict(cloud_ply=cloud_path, mesh_ply=mesh_path, cloud_glb=cloud_glb, mesh_glb=mesh_glb, preview=preview,
                 trajectory=trajectory, frames=frame_csv)
    if not o3d.io.write_point_cloud(str(cloud_path), cloud):
        raise OSError(f"Could not write {cloud_path}")
    if not o3d.io.write_triangle_mesh(str(mesh_path), mesh, write_vertex_colors=seq.color, write_triangle_uvs=False):
        raise OSError(f"Could not write {mesh_path}")
    cloud_count, mesh_count = len(cloud.points), mesh_counts["exported"]
    cloud, mesh = o3d.io.read_point_cloud(str(cloud_path)), o3d.io.read_triangle_mesh(str(mesh_path))
    if (len(cloud.points) != cloud_count or cloud.has_colors() != seq.color
            or not np.isfinite(np.asarray(cloud.points)).all()):
        raise ValueError(f"Point PLY failed read-back: {cloud_path}")
    if (len(mesh.vertices) != mesh_count["vertices"] or len(mesh.triangles) != mesh_count["triangles"]
            or not mesh.has_vertex_normals() or mesh.has_vertex_colors() != seq.color
            or not np.isfinite(np.asarray(mesh.vertices)).all()):
        raise ValueError(f"Triangle PLY failed read-back: {mesh_path}")
    write_glb(cloud_glb, "Fused points", cloud, points=True)
    write_glb(mesh_glb, "TSDF surface", mesh)
    _save_csv(trajectory, poses)
    _save_csv(frame_csv, frames)
    if not seq.temporal:
        files["objects"] = root / "objects.csv"
        _save_csv(files["objects"], tracks, ["frame", "nominal_seconds", "object_id", "position_kind",
                                             "east_m", "north_m", "up_m", "sampled_points"])
    exported = perf_counter()

    scene = ray_scene(mesh)
    agreement = input_agreement(scene, probes)
    metrics = evaluate(mesh, cloud, truth, samples=samples, tolerance_m=tolerance) if truth is not None else None
    _, components, areas = mesh.cluster_connected_triangles()
    faces = np.asarray(mesh.triangles)
    edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
    _, edge_counts = np.unique(edges, axis=0, return_counts=True)
    assessed = perf_counter()
    contact_sheet(observations, seq, scene, (opt.min_depth, opt.max_depth), tolerance,
                  f"{reader.root.name}  |  TSDF {opt.voxel_m:g} m / {opt.sdf_trunc_m:g} m", preview)
    stats = dict(
        id=name, settings=asdict(opt), counts=dict(totals), integrated_frames=sum(r["static_input"] > 0 for r in frames),
        mesh=dict(**mesh_count, extraction_counts=mesh_counts, area_m2=float(sum(areas)), components=len(components),
                  boundary_edges=int((edge_counts == 1).sum()), nonmanifold_edges=int((edge_counts > 2).sum()),
                  aabb_m=_bounds(mesh), vertex_colors=mesh.has_vertex_colors(), ply_sha256=sha256(mesh_path)),
        point_cloud=dict(points=cloud_count, vertex_colors=cloud.has_colors(), aabb_m=_bounds(cloud), **point_stats),
        input_view_static_agreement=agreement,
        timing_s=dict(reconstruction=reconstructed-begun, export_and_verification=exported-reconstructed,
                      assessment=assessed-exported, total=perf_counter()-begun),
        files={key: path.relative_to(dest).as_posix() for key, path in files.items()},
        **({"geometry_metrics": metrics} if metrics is not None else {}),
    )
    print(f"{name}: {len(cloud.points):,} points, {len(mesh.triangles):,} faces | {root}", flush=True)
    return stats


def build(session, schema, start, stop, dest, options, *, gt_path=None, evidence=None, samples=50000,
          tolerance=.08):
    begun = perf_counter()
    if dest.exists() and (not dest.is_dir() or any(dest.iterdir())):
        raise ValueError(f"Output not empty: {dest}; choose a new directory")
    if not options or samples < 1 or not np.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("Need TSDF settings, positive samples and a finite positive tolerance")
    for opt in options:
        opt.check()
    if len({(o.voxel_m, o.sdf_trunc_m) for o in options}) != len(options):
        raise ValueError("Use distinct TSDF configurations")
    with SessionReader(session, schema=schema) as reader:
        profile = verify_profile(reader)
        if stop is None:
            stop = reader.expected_frames
            if stop is None:
                raise ValueError("Session has no declared frame count; specify --count or --end")
        if start < 0 or stop <= start or (reader.expected_frames is not None and stop > reader.expected_frames):
            raise ValueError(f"Invalid selected frame interval [{start}, {stop})")
        truth, provenance = ground_truth(reader, gt_path, evidence)
        info = dict(name=reader.root.resolve().name, path=_relative(reader.root, dest),
                    id=reader.manifest.get("session_id"), fixture_id=reader.manifest.get("fixture_id"),
                    synthetic=reader.manifest.get("synthetic") is True,
                    fps=str(reader.fps), declared_frames=reader.expected_frames,
                    schema="schema.yaml", schema_sha256=sha256(schema),
                    source_sha256=_source_hashes(reader, start, stop))
        intr = reader.get_camera_intrinsics()
        near_plane_cm = reader.near_plane_cm
        dynamics = reader.config["dynamics"]
        variants = [_variant(reader, start, stop, dest, opt, truth, samples, tolerance) for opt in options]
    snapshot = dest / info["schema"]
    shutil.copyfile(schema, snapshot)
    if truth is not None:
        if not o3d.io.write_triangle_mesh(str(dest / "reference_static.ply"), truth, write_triangle_uvs=False):
            raise OSError("Could not export reference mesh")
        provenance["reference_ply_enu"] = "reference_static.ply"

    report = dict(
        format_version=REPORT_VERSION, session=info, frame_range_half_open=[start, stop], coordinate_system="local metric ENU",
        rgb_registration=profile.get("rgb"), depth_K=intr.K.tolist(), depth_size_wh=[intr.width, intr.height],
        pixel_center_offset=profile["pixel_center_offset"], near_plane_cm=near_plane_cm,
        dynamics=dynamics, pose="T_world_camera: RDF -> ENU, metres; CSV t00..t33, row-major, column-vector transform",
        gt_tolerance_m=tolerance,
        export_coordinates=dict(ply="(E, N, U), metres, +Z up", glb="(E, U, -N), metres, +Y up; linear vertex colours"),
        ground_truth=provenance, variants=variants, elapsed_s=perf_counter() - begun,
        limitations=LIMITATIONS, versions=dict(open3d=o3d.__version__, numpy=np.__version__, trimesh=trimesh.__version__,
                                               python=platform.python_version(), omp_num_threads=os.getenv("OMP_NUM_THREADS")),
    )
    (dest / "quality.md").write_text(_markdown(report), encoding="utf-8")
    (dest / "quality.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    return report
