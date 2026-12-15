"""Export and inspect a reconstructed camera/world point-cloud pair."""

import json
from pathlib import Path

from src.dataset.schema import read_json
from src.dataset.session import SessionReader
from src.reconstruction.session_cloud import reconstruct

ROOT = Path(__file__).resolve().parents[2]


def choose_schema(root, explicit):
    if explicit:
        return explicit
    manifest = read_json(root / "session.json")
    if manifest.get("synthetic") is True and manifest.get("fixture_id") == "metric-calibration-v1":
        return ROOT / "configs/calibration.yaml"
    path = root / "reconstruction.yaml"
    if path.is_file():
        return path
    raise ValueError("Missing reviewed reconstruction.yaml in the session. Supply --schema FILE. "
                     "Relative-only demo depth cannot be reconstructed in metres; use a sequence or calibration demo.")


def add_arguments(parser):
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--frame", type=int, required=True)
    parser.add_argument("--schema", type=Path, help="Reviewed field map plus reconstruction profile")
    parser.add_argument("--min-depth", type=float, default=0., help="Inclusive axial lower bound (metres)")
    parser.add_argument("--max-depth", type=float, help="Inclusive axial upper bound (metres)")
    parser.add_argument("--stride", type=int, default=1, help="Sample every N rows and columns")
    parser.add_argument("--out", type=Path, help="New/empty output directory for this frame")
    parser.add_argument("--view", action="store_true", help="Show RGB, depth and both clouds in successive Open3D windows")
    parser.add_argument("--capture", action="store_true", help="Save actual Open3D framebuffer PNGs (graphics context required)")


def run(args):
    schema = choose_schema(args.session, args.schema)
    dest = args.out or Path("outputs") / args.session.resolve().name / f"frame_{args.frame:06d}"
    if dest.exists() and any(dest.iterdir()):
        raise ValueError(f"Output is not empty: {dest}. Select a new --out; nothing was overwritten.")
    with SessionReader(args.session, schema=schema) as reader:
        frame = reconstruct(reader, args.frame, z_min=args.min_depth, z_max=args.max_depth, stride=args.stride)
    import open3d as o3d
    from src.visualization.cloud import capture_views, geometry_pair, review_image, view_interactive
    pair = geometry_pair(frame)
    dest.mkdir(parents=True, exist_ok=True)
    for name, cloud in zip(("camera", "world"), pair):
        if not o3d.io.write_point_cloud(str(dest / f"{name}.ply"), cloud, write_ascii=False):
            raise OSError(f"Open3D failed to write {name}.ply")
    review_image(frame, dest / "review.png")
    frame.report.update(schema=str(schema.resolve()), open3d=o3d.__version__)
    (dest / "report.json").write_text(json.dumps(frame.report, indent=2, allow_nan=False), encoding="utf-8")
    print(f"{len(frame.camera):,} vertices | metres | {dest.resolve()}")
    if args.capture:
        capture_views(frame, pair, dest)
    if args.view:
        view_interactive(frame, pair)
    return 0
