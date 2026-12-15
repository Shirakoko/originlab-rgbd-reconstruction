"""Session acquisition and inspection commands for the reconstruction CLI."""

import json
import os
import sys
from pathlib import Path
from uuid import UUID

import pyarrow.parquet as pq
from huggingface_hub import snapshot_download
from huggingface_hub.errors import GatedRepoError, LocalTokenNotFoundError

from src.dataset.audit import audit
from src.dataset.schema import iter_jsonl, read_json
from src.dataset.session import CAMERA, CONTRACT, DEPTH_META, FRAME_TABLE, SESSION, VIDEO, WORLD, SessionReader, sources
from src.visualization.preview import contact_sheet, trajectory

REPO = "originlab/game-recordings-v4"
REVISION = "528f0bf140eb3026e9d1910556a56e60ad81e4b9"
DEFAULT_SAMPLE = "d5389dcf-d386-4f62-943c-478593f202cc"
SCHEMA_FILES = (SESSION, CONTRACT, DEPTH_META, WORLD, CAMERA, FRAME_TABLE, "tables/conversion_manifest.json")


def save_json(path: Path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as file:
        json.dump(obj, file, ensure_ascii=False, allow_nan=False, indent=2)
        file.write("\n")


def download(args) -> int:
    sample = f"samples/{args.sample}"
    files = [f"{sample}/{item}" for item in SCHEMA_FILES]
    if args.scope == "full":
        files = [f"{sample}/*"]
    elif args.scope == "core":
        files.extend(f"{sample}/{item}" for item in VIDEO.values())
    files += ["README.md", "LICENSE.md", "tools/load_session.py", "metadata/*.parquet"]
    try:
        snapshot_download(repo_id=REPO, repo_type="dataset", revision=REVISION, local_dir=args.root,
                          allow_patterns=files, token=True)
    except (GatedRepoError, LocalTokenNotFoundError):
        print(f"Access required: request access at https://huggingface.co/datasets/{REPO} "
              "and then run 'hf auth login' locally. Do not share your token in chat.", file=sys.stderr)
        return 2
    print(args.root / sample)
    return 0


def probe(args) -> int:
    root = args.session
    if not root.is_dir():
        raise FileNotFoundError(root)
    report = {"session_path": str(root), "files": {}}
    for name in (*SCHEMA_FILES, *VIDEO.values()):
        file = root / name
        report["files"][name] = file.stat().st_size if file.is_file() else None
    for name in (SESSION, CONTRACT, WORLD, "tables/conversion_manifest.json"):
        if report["files"][name] is not None:
            report[name] = read_json(root / name)
    for name in (DEPTH_META, CAMERA):
        if report["files"][name] is not None:
            rows = iter_jsonl(root / name)
            try:
                report[name] = next(rows, None)
            finally:
                rows.close()
    if report["files"][FRAME_TABLE] is not None:
        table = pq.ParquetFile(root / FRAME_TABLE)
        report[FRAME_TABLE] = {"rows": table.metadata.num_rows, "schema": str(table.schema_arrow)}
    # Discovery hints only. Neither a filename nor an "annotation" column
    # establishes pixel registration, persistent IDs, or a complete motion track.
    terms = ("instance", "segment", "mask", "motion", "track", "flow", "object", "actor", "annotation")
    def hint(name):
        return any(term in name.lower() for term in terms)
    candidates = []
    for directory, dirs, files in os.walk(root):
        base = Path(directory)
        for name in dirs.copy():
            if hint(name):
                candidates.append((base / name).relative_to(root).as_posix() + "/")
                dirs.remove(name)  # do not inventory thousands of per-frame images
        candidates.extend((base / name).relative_to(root).as_posix() for name in files if hint(name))
    report["dynamic_annotation_review"] = {
        "candidate_paths": sorted(candidates),
        "candidate_frame_columns": [c for c in table.schema_arrow.names if hint(c)] if report["files"][FRAME_TABLE] is not None else [],
        "note": "Hints only. Review schemas, units, frame IDs, mask registration and coverage before declaring dynamics.source.",
    }
    report["media"] = {key: source.describe() for key, source in sources(root).items()
                       if report["files"][VIDEO[key]] is not None}
    if args.output is not None:
        save_json(args.output, report)
        print(args.output)
    else:
        print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
    return 0


def run_audit(args) -> int:
    with SessionReader(args.session, schema=args.schema) as reader:
        report = audit(reader, args.out / "timing.csv", depth_step=args.depth_step)
    path = args.out / "audit.json"
    save_json(path, report)
    print(f"{path} | {len(report['issues'])} issue(s)")
    return 2 if report["issues"] else 0


def preview(args) -> int:
    with SessionReader(args.session, schema=args.schema) as reader:
        synthetic = bool(reader.config.get("synthetic_fixture"))
        frames = [
            contact_sheet(reader.get_frame(index), args.out / f"frame_{index:06}.png", synthetic=synthetic)
            for index in sorted(set(args.frames))
        ]
        count = trajectory(reader, args.out / "trajectory.png", synthetic=synthetic)
        path = args.out / "sample_frames.json"
        save_json(path, {"field_map_evidence": reader.config["evidence"], "synthetic_fixture": synthetic,
                         "fps": str(reader.fps), "valid_trajectory_poses": count, "frames": frames})
    print(path)
    return 0


def add_commands(cmds):
    command = cmds.add_parser("download", help="Download one authorized sample at the pinned revision")
    command.add_argument("--sample", type=lambda value: str(UUID(value)), default=DEFAULT_SAMPLE)
    command.add_argument("--scope", choices=("schema", "core", "full"), default="schema")
    command.add_argument("--root", type=Path, default=Path("data/v4"))
    command.set_defaults(run=download)
    command = cmds.add_parser("probe", help="Inspect actual metadata and available first-frame media info; no field map needed")
    command.add_argument("session", type=Path)
    command.add_argument("--output", type=Path)
    command.set_defaults(run=probe)
    for name, fn in (("audit", run_audit), ("preview", preview)):
        command = cmds.add_parser(name)
        command.add_argument("session", type=Path)
        command.add_argument("--schema", type=Path, required=True)
        command.add_argument("--out", type=Path, required=True)
        if name == "audit":
            command.add_argument("--depth-step", type=int, default=120)
        else:
            command.add_argument("--frames", type=int, nargs="+", required=True)
        command.set_defaults(run=fn)
