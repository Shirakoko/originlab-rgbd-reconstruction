"""Inspect and reconstruct RGB-D sessions; generate and validate synthetic demos."""

import argparse
import json
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import av
from src.dataset import commands as dataset
from src.dataset.session import SessionReader
from src.reconstruction import frame_export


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


def run_validation(args):
    from src.fixtures.validation import evaluate_comparison
    if args.out.exists():
        raise ValueError(f"Output already exists: {args.out}")
    results = evaluate_comparison(args.comparison_dir)
    data = json.dumps(results, indent=2, allow_nan=False)
    with args.out.open("x", encoding="utf-8") as file:
        file.write(data + "\n")
    print(data)
    return 0


def run_fusion(args):
    from src.reconstruction.fusion import Settings, fuse, save_csv
    schema = frame_export.choose_schema(args.session, args.schema)
    compare = args.command == "compare"
    counts = args.counts if compare else [args.end - args.start if args.end is not None else args.count]
    if args.start < 0 or any(n <= 0 for n in counts) or len(counts) != len(set(counts)):
        raise ValueError("Use positive, distinct lengths and a nonnegative start (end is exclusive)")
    opt = Settings(min_depth=args.min_depth, max_depth=args.max_depth, stride=args.stride, voxel_m=args.voxel,
                   sor_neighbors=args.sor_neighbors, sor_std=args.sor_std, offsets=tuple(args.offsets),
                   abs_m=args.abs_m, rel=args.rel, min_views=args.min_views)
    dest = args.out or Path("outputs") / args.session.resolve().name / f"{args.command}_{args.start}_{'-'.join(map(str, counts))}"
    if dest.exists() and any(dest.iterdir()):
        raise ValueError(f"Output is not empty: {dest}. Choose a new --out; nothing was overwritten.")
    with SessionReader(args.session, schema=schema) as r:
        if r.expected_frames is not None and args.start + max(counts) > r.expected_frames:
            raise ValueError(f"Requested range exceeds declared {r.expected_frames} frames")
    summaries, runs = [], []
    for n in counts:
        out = dest / f"frames_{n:03}" if compare else dest
        with SessionReader(args.session, schema=schema) as r:
            report = fuse(r, args.start, args.start + n, out, opt)
        totals, aabb = report["counts"], report["aabb_m"]
        summaries.append(dict(start=args.start, end_exclusive=args.start+n, frames=n, mode=report["dynamics"]["source"],
                              static_input=totals["static_input"], occupied_voxels=totals["occupied_voxels"],
                              final_points=totals["final_points"], elapsed_s=report["elapsed_s"],
                              **{f"{axis}_{key}_m": val for key, xyz in aabb.items() for axis, val in zip("ENU", xyz)}))
        runs.append((out, report))
        print(f"{n} frames | {totals['final_points']:,} static points | {report['elapsed_s']:.3f} s | {out}")
    if compare:
        from src.visualization.fusion import comparison_image
        save_csv(dest / "comparison.csv", summaries)
        comparison_image(runs, dest / "comparison.png")
    return 0


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cmds = cli.add_subparsers(dest="command", required=True)
    dataset.add_commands(cmds)
    p = cmds.add_parser("frame", help="Reconstruct one camera/world point cloud")
    frame_export.add_arguments(p)
    p.set_defaults(run=frame_export.run)
    for name in ("fuse", "compare"):
        p = cmds.add_parser(name, help="Fuse a consecutive interval" if name == "fuse" else "Compare independent runs from the same first frame")
        p.add_argument("--session", required=True, type=Path)
        p.add_argument("--schema", type=Path, help="Reviewed session field map (default: session reconstruction.yaml)")
        p.add_argument("--out", type=Path, help="New/empty directory")
        p.add_argument("--start", type=int, default=0)
        if name == "fuse":
            length = p.add_mutually_exclusive_group(required=True)
            length.add_argument("--count", type=int)
            length.add_argument("--end", type=int, help="Exclusive end frame")
        else:
            p.add_argument("--counts", nargs="+", type=int, default=[10, 50, 100])
        p.add_argument("--min-depth", type=float, default=.1, help="Minimum axial Z in metres")
        p.add_argument("--max-depth", type=float, default=50., help="Maximum axial Z in metres")
        p.add_argument("--stride", type=int, default=1)
        p.add_argument("--voxel", type=float, default=.05, help="World voxel edge in metres")
        p.add_argument("--sor-neighbors", type=int, default=20)
        p.add_argument("--sor-std", type=float, default=2.)
        p.add_argument("--offsets", type=int, nargs="+", default=[1, 4], help="Temporal reference distances in frames (both directions)")
        p.add_argument("--abs-m", type=float, default=.035, help="Absolute depth-consistency tolerance in metres")
        p.add_argument("--rel", type=float, default=.01, help="Relative depth-consistency tolerance")
        p.add_argument("--min-views", type=int, default=2, help="Required agreeing other frames (temporal mode only)")
        p.set_defaults(run=run_fusion)
    p = cmds.add_parser("demo", help="Generate a synthetic RGB-D session (requires dev dependencies)")
    p.add_argument("kind", choices=("sequence", "calibration", "decoder"),
                   help="Continuous metric scene, coordinate calibration, or relative-depth synchronization fixture")
    p.add_argument("--out", required=True, type=Path, help="New/empty session directory")
    p.add_argument("--with-instances", action="store_true", help="Include registered instance masks in a sequence")
    p.set_defaults(run=run_demo)
    p = cmds.add_parser("validate-demo", help="Compare saved synthetic sequence outputs with their ground truth")
    p.add_argument("comparison_dir", type=Path, help="Directory emitted by compare")
    p.add_argument("--out", required=True, type=Path, help="New validation JSON file")
    p.set_defaults(run=run_validation)
    args = cli.parse_args(argv)
    try:
        return args.run(args)
    except (av.FFmpegError, ImportError, OSError, IndexError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"{args.command}: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
