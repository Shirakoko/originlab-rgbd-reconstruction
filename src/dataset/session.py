"""Read the documented v0.4.0 layout with an evidence-backed field map."""

from collections import defaultdict
from dataclasses import dataclass
from fractions import Fraction
from functools import cached_property
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq

from src.dataset.schema import UniqueFrameRows, field, frame_id, iter_jsonl, load_schema, number, read_json, value
from src.decoders.depth import DepthFrame, decode_depth
from src.decoders.video import FrameTiming, VideoSource, pixels

SESSION = "session.json"
CONTRACT = "depth/decode_contract.json"
WORLD = "telemetry/world.json"
DEPTH_META = "depth/depth_meta.jsonl"
FRAME_TABLE = "tables/frames.parquet"
CAMERA = "telemetry/camera.jsonl"
VIDEO = {"rgb": "video/prehud.mp4", "depth": "depth/depth.hevc", "normal": "video/normals.mp4"}


def sources(root: Path) -> dict[str, VideoSource]:
    return {
        "rgb": VideoSource(root / VIDEO["rgb"], codec="h264"),
        "depth": VideoSource(root / VIDEO["depth"], demuxer="hevc", codec="hevc"),
        "normal": VideoSource(root / VIDEO["normal"]),
    }


@dataclass(frozen=True)
class Intrinsics:
    K: np.ndarray
    width: int
    height: int
    pixel_convention: str | None
    source: str = CONTRACT


@dataclass(frozen=True)
class CameraPose:
    position: np.ndarray
    euler: np.ndarray
    euler_fields: tuple[str, ...]
    position_unit: str | None
    euler_unit: str | None
    world_axes: str | None
    angle_convention: str | None
    qpc: int | None
    source: str = FRAME_TABLE


@dataclass(frozen=True)
class Frame:
    index: int
    nominal_seconds: float
    rgb: np.ndarray
    depth: DepthFrame
    normal_rgb: np.ndarray
    pose: CameraPose | None
    timings: dict[str, FrameTiming]
    depth_metadata: dict


class SessionReader:
    def __init__(self, session_path: str | Path, *, schema: str | Path):
        self.root = Path(session_path)
        self.config = load_schema(Path(schema))
        self.manifest = read_json(self.root / SESSION)
        if self.config.get("synthetic_fixture") and self.manifest.get("synthetic") is not True:
            raise ValueError("The synthetic field map is not valid for Origin Lab samples")
        self.decode_contract = read_json(self.root / CONTRACT)
        self.world = read_json(self.root / WORLD) if (self.root / WORLD).is_file() else None
        self.fps = Fraction(str(value(self.config["fps"], self.manifest)))
        if self.fps <= 0:
            raise ValueError("Session FPS must be positive")
        count_spec = self.config.get("frame_count")
        self.expected_frames = frame_id(value(count_spec, self.manifest)) if count_spec else None
        self.media = sources(self.root)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        for source in self.media.values():
            source.close()

    def get_metadata(self) -> dict:
        return {
            "manifest": self.manifest, "decode_contract": self.decode_contract, "world": self.world,
            "field_map_evidence": self.config["evidence"], "fps": str(self.fps),
            "expected_frames": self.expected_frames, "depth_metric_enabled": self.near_plane_cm is not None,
            "normal": {"space": "world (README)", "returned_as": "encoded RGB24", "vector_decode": None},
        }

    @cached_property
    def near_plane_cm(self):
        spec = self.config["depth"].get("metric")
        if spec is None:
            return None
        if spec.get("rule") != "readme_relative_times_near_plane_cm" or not spec.get("evidence"):
            raise ValueError("Specify the verified metric rule and supporting contract evidence, or disable it")
        near = number(field(self.decode_contract, spec["near_plane_cm"]))
        if near <= 0:
            raise ValueError("Near plane must be positive")
        return near

    @cached_property
    def depth_rows(self):
        key = self.config["depth"]["frame_key"]
        return UniqueFrameRows.build(iter_jsonl(self.root / DEPTH_META), lambda row: field(row, key))

    @cached_property
    def pose_rows(self):
        spec = self.config["pose"]
        columns = [spec["frame_column"], *spec["position_columns"], *spec["euler_columns"]]
        if spec.get("qpc_column"):
            columns.append(spec["qpc_column"])
        if len(spec["position_columns"]) != 3 or len(spec["euler_columns"]) != 3:
            raise ValueError("Pose must map three position fields and three declared Euler fields")
        if len(set(columns)) != len(columns):
            raise ValueError("Pose columns must be distinct")
        parquet = pq.ParquetFile(self.root / FRAME_TABLE)
        missing = sorted(set(columns).difference(parquet.schema_arrow.names))
        if missing:
            raise ValueError(f"{FRAME_TABLE}: field map references absent columns {missing}")
        rows = (row for batch in parquet.iter_batches(columns=columns) for row in batch.to_pylist())
        return UniqueFrameRows.build(rows, lambda row: row[spec["frame_column"]])

    @cached_property
    def _camera_samples(self):
        spec = self.config.get("camera_samples")
        if spec is None:
            return None
        grouped = defaultdict(list)
        regressions = missing_qpc = 0
        prev = None
        for raw in iter_jsonl(self.root / CAMERA):
            index = frame_id(field(raw, spec["frame_key"]))
            qpc = field(raw, spec["qpc_key"])
            if type(qpc) is not int or qpc < 0:
                missing_qpc += 1
            else:
                if prev is not None and qpc < prev:
                    regressions += 1
                prev = qpc
            grouped[index].append(raw)
        return grouped, regressions, missing_qpc

    def get_camera_samples(self, frame_index: int) -> tuple[dict, ...] | None:
        """All source samples at k, in file order; None if raw mapping is unavailable."""
        index = frame_id(frame_index)
        samples = self._camera_samples
        return None if samples is None else tuple(samples[0].get(index, ()))

    def camera_sample_summary(self, count: int) -> dict | None:
        samples = self._camera_samples
        if samples is None:
            return None
        groups, regressions, missing_qpc = samples
        return {
            "samples": sum(map(len, groups.values())), "frames_with_samples": len(groups),
            "out_of_range_frame_ids": sum(index >= count for index in groups),
            "qpc_regressions": regressions, "invalid_qpc_samples": missing_qpc,
        }

    def depth_parameters(self, frame_index: int) -> tuple[dict, float]:
        index = frame_id(frame_index)
        if index not in self.depth_rows.rows:
            raise ValueError(f"{DEPTH_META}: missing or non-unique frame {index}")
        row = self.depth_rows.rows[index]
        try:
            k = number(value(self.config["depth"]["k"], row))
            if k <= 0:
                raise ValueError("K must be positive")
        except ValueError as exc:
            raise ValueError(f"{DEPTH_META}: frame {index}: {exc}") from exc
        return row, k

    @cached_property
    def _intrinsics(self) -> Intrinsics:
        spec = self.config["depth"]["intrinsics"]
        width, height = (frame_id(field(self.decode_contract, spec[key])) for key in ("width", "height"))
        if spec.get("matrix"):
            mat = field(self.decode_contract, spec["matrix"])
            if not isinstance(mat, list) or len(mat) != 3 or any(not isinstance(r, list) or len(r) != 3 for r in mat):
                raise ValueError("Expected an explicit 3x3 depth-raster intrinsics matrix")
            K = np.array([[number(cell) for cell in row] for row in mat], dtype=np.float64)
        else:
            fx, fy, cx, cy = (number(field(self.decode_contract, spec[key])) for key in ("fx", "fy", "cx", "cy"))
            skew = number(value(spec["skew"], self.decode_contract))
            K = np.array([[fx, skew, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        if min(K[0, 0], K[1, 1], width, height) <= 0:
            raise ValueError("Pinhole focal lengths and raster size must be positive")
        return Intrinsics(K, width, height, spec.get("pixel_convention"))

    def get_camera_intrinsics(self) -> Intrinsics:
        return self._intrinsics

    def get_camera_pose(self, frame_index: int) -> CameraPose | None:
        index = frame_id(frame_index)
        spec = self.config["pose"]
        row = self.pose_rows.rows.get(index)
        if row is None:
            return None
        try:
            pos = np.array([number(row[c]) for c in spec["position_columns"]], dtype=np.float64)
            angles = np.array([number(row[c]) for c in spec["euler_columns"]], dtype=np.float64)
        except ValueError:
            return None
        qpc = row.get(spec.get("qpc_column"))
        return CameraPose(pos, angles, tuple(spec["euler_columns"]), spec.get("position_unit"),
                          spec.get("euler_unit"), spec.get("world_axes"), spec.get("angle_convention"),
                          qpc if type(qpc) is int and qpc >= 0 else None)

    def get_rgb(self, frame_index: int) -> np.ndarray:
        return pixels(self.media["rgb"].get(frame_id(frame_index))[1], "rgb24")

    def get_normal(self, frame_index: int) -> np.ndarray:
        """Return encoded RGB24, not a decoded XYZ vector field."""
        return pixels(self.media["normal"].get(frame_id(frame_index))[1], "rgb24")

    def decode_depth_frame(self, frame, k: float) -> DepthFrame:
        if frame.format.components[0].bits != 10:
            raise ValueError(f"Expected a 10-bit HEVC frame, got {frame.format.name}")
        return decode_depth(pixels(frame, "gray16le"), k, self.near_plane_cm)

    def get_depth(self, frame_index: int) -> DepthFrame:
        _, k = self.depth_parameters(frame_index)
        return self.decode_depth_frame(self.media["depth"].get(frame_index)[1], k)

    def get_frame(self, frame_index: int) -> Frame:
        index = frame_id(frame_index)
        media = {name: source.get(index) for name, source in self.media.items()}
        row, k = self.depth_parameters(index)
        return Frame(
            index, float(index / self.fps), pixels(media["rgb"][1], "rgb24"),
            self.decode_depth_frame(media["depth"][1], k), pixels(media["normal"][1], "rgb24"),
            self.get_camera_pose(index), {name: item[0] for name, item in media.items()}, row,
        )
