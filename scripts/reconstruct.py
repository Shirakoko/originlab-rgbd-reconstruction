"""Reconstruct an RGB-D session, export and assess the result, and inspect it in Open3D."""

import argparse
from itertools import count
import os
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import av
from src.dataset import commands as dataset
from src.reconstruction import frame_export


def default_result(session):
    base = Path("outputs", "reconstruction", session.resolve().name)
    for number in count(1):
        candidate = base if number == 1 else base.with_name(f"{base.name}-{number}")
        if not candidate.exists() or (candidate.is_dir() and not any(candidate.iterdir())):
            return candidate


def run_session(args):
    os.environ.setdefault("OMP_NUM_THREADS", "4")
    from src.reconstruction.pipeline import build
    from src.reconstruction.settings import ReconstructionSettings

    shared = {key: getattr(args, key) for key in (
        "min_depth", "max_depth", "abs_m", "rel", "min_views", "min_component_triangles",
        "target_triangles", "sor_neighbors", "sor_std",
    )}
    shared["offsets"] = tuple(args.offsets)
    configs = [ReconstructionSettings(v, t, **shared) for v, t in (args.tsdf or [(.04, .12), (.08, .24)])]
    stop = args.start + args.count if args.count is not None else args.end
    dest = args.out if args.out is not None else default_result(args.session)
    build(args.session, frame_export.choose_schema(args.session, args.schema), args.start, stop, dest, configs,
          gt_path=args.gt_mesh, evidence=args.gt_evidence, samples=args.gt_samples, tolerance=args.gt_tolerance)
    print(dest / "quality.md", flush=True)
    if not args.no_view:
        show_result(dest)
    return 0


def show_result(path, variant=None, frame=None):
    os.environ.setdefault("OMP_NUM_THREADS", "4")
    from src.visualization.review_gui import open_review
    open_review(path / "quality.json" if path.is_dir() else path, variant, frame)


def run_view(args):
    show_result(args.result, args.variant, args.frame)
    return 0


def add_session_commands(cmds):
    p = cmds.add_parser("fit-cloud", help="Fit pyRANSAC-3D primitives to metric ENU XYZ observations")
    p.add_argument("--cloud", type=Path, required=True, help="Point PLY in metres")
    p.add_argument("--out", type=Path, required=True, help="New fit directory for make-primitives")
    p.add_argument("--epsilon", type=float, default=.065, help="Point to surface tolerance (m)")
    p.add_argument("--cell", type=float, default=.22, help="Support footprint raster spacing (m)")
    p.add_argument("--min-support", type=int, default=90)
    p.add_argument("--seed", type=int, default=27)
    def run_cloud(args):
        from src.reconstruction.cloud_fit import cli
        return cli(args)
    p.set_defaults(run=run_cloud)

    p = cmds.add_parser("make-primitives", help="Export the fitted point-cloud planes and cylinders")
    p.add_argument("--fit",type=Path,required=True,help="Directory with fit.json and support.npz")
    p.add_argument("--out",type=Path,required=True,help="New output directory")
    p.add_argument("--views",type=Path,help="NPZ: depth_m [N,H,W], K, T_world_camera, frame_ids")
    p.add_argument("--front-penalty",type=float,default=2.,help="Cost of a false foreground hit relative to a correct hit (requires --views)")
    p.add_argument("--footprint-pad",type=float,default=.48,help="Extend each plane boundary by this fraction of the cell width (0–1)")
    def make_primitives(args):
        from src.reconstruction.point_primitives import build
        r=build(args.fit,args.out,args.views,front_penalty=args.front_penalty,footprint_pad=args.footprint_pad)
        print(f"{args.out}: {r['counts']} ({r['mode']})")
        return 0
    p.set_defaults(run=make_primitives)

    p = cmds.add_parser("run", help="Reconstruct, export, evaluate, and open a session")
    p.add_argument("--session", type=Path, required=True)
    p.add_argument("--schema", type=Path, help="Reviewed field map (default: session reconstruction.yaml)")
    p.add_argument("--out", type=Path, help="New/empty directory (default: outputs/reconstruction/<session> with a suffix if needed)")
    p.add_argument("--start", type=int, default=0)
    interval = p.add_mutually_exclusive_group()
    interval.add_argument("--count", type=int, help="Frames to reconstruct (default: through the declared end)")
    interval.add_argument("--end", type=int, help="Exclusive source frame index")
    p.add_argument("--tsdf", type=float, nargs=2, metavar=("VOXEL_M", "BAND_M"), action="append",
                   help="Repeat to compare settings; default: .04 .12 and .08 .24")
    p.add_argument("--min-depth", type=float, default=.1)
    p.add_argument("--max-depth", type=float, default=8., help="Maximum axial Z in metres")
    p.add_argument("--offsets", type=int, nargs="+", default=[1, 4])
    p.add_argument("--abs-m", type=float, default=.035)
    p.add_argument("--rel", type=float, default=.01)
    p.add_argument("--min-views", type=int, default=2)
    p.add_argument("--min-component-triangles", type=int, default=12)
    p.add_argument("--target-triangles", type=int, default=20000, help="0 disables decimation")
    p.add_argument("--sor-neighbors", type=int, default=20, help="Neighbours in point-cloud outlier removal")
    p.add_argument("--sor-std", type=float, default=2., help="Standard deviation threshold for outlier removal")
    p.add_argument("--gt-mesh", type=Path, help="Optional full static triangle mesh, already aligned in metric ENU")
    p.add_argument("--gt-evidence", help="Provenance, completeness and ENU alignment of explicit reference")
    p.add_argument("--gt-samples", type=int, default=50000, help="Area-weighted sample count per surface")
    p.add_argument("--gt-tolerance", type=float, default=.08, help="GT coverage/normal matching tolerance in metres")
    p.add_argument("--no-view", action="store_true", help="Export and assess normally without opening a window")
    p.set_defaults(run=run_session)

    p = cmds.add_parser("view", help="Reopen an existing result without reconstructing")
    p.add_argument("result", type=Path, help="Result directory or its quality.json")
    p.add_argument("--variant", help="Initial variant ID from quality.json")
    p.add_argument("--frame", type=int, help="Initial absolute source ordinal (default: first selected)")
    p.set_defaults(run=run_view)


def run_demo(args):
    if args.with_instances and args.kind != "sequence":
        raise ValueError("--with-instances is only for the continuous sequence")
    if args.kind == "sequence":
        from src.fixtures.sequence import build
        build(args.out, instances=args.with_instances)
    else:
        if args.kind == "calibration":
            from src.fixtures.calibration import build
        else:
            from src.fixtures.decoder import build
        build(args.out)
    print(args.out)
    return 0


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cmds = cli.add_subparsers(dest="command", required=True)
    add_session_commands(cmds)
    dataset.add_commands(cmds)
    p = cmds.add_parser("frame", help="Diagnose calibration with one source frame")
    frame_export.add_arguments(p)
    p.set_defaults(run=frame_export.run)
    p = cmds.add_parser("demo", help="Generate a synthetic RGB-D session (requires dev dependencies)")
    p.add_argument("kind", choices=("sequence", "calibration", "decoder"),
                   help="Continuous metric scene, coordinate calibration, or relative-depth synchronization fixture")
    p.add_argument("--out", required=True, type=Path, help="New/empty session directory")
    p.add_argument("--with-instances", action="store_true", help="Include registered instance masks in a sequence")
    p.set_defaults(run=run_demo)
    args = cli.parse_args(argv)
    try:
        return args.run(args)
    except (av.FFmpegError, ImportError, OSError, IndexError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"{args.command}: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
