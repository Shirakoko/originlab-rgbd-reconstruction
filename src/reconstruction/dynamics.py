"""Static admission rules. SOR is deliberately not part of this module."""

from pathlib import Path

import cv2
import numpy as np

from src.dataset.schema import UniqueFrameRows, frame_id, iter_jsonl


def temporal_filter(world, references, K, center, abs_m, rel, min_views=2):
    """Reproject the candidate into *other* depth frames. Occlusions do not vote."""
    votes = np.zeros(len(world), np.int32)
    contradicted = np.zeros(len(world), bool)
    for t, depth in references:
        p = (world - t[:3, 3]) @ t[:3, :3]
        front = np.flatnonzero(p[:, 2] > 0)
        q = p[front] @ K.T
        uv = q[:, :2] / q[:, 2:] - center
        h, w = depth.shape
        inside = ((uv >= -.5) & (uv < [w - .5, h - .5])).all(1)
        u, v = np.floor(uv[inside] + .5).astype(np.intp).T
        ix = front[inside]
        predicted, observed = p[ix, 2], depth[v, u]
        tol = abs_m + rel * predicted
        delta = observed - predicted
        # A farther measurement saw free space at the candidate's position.
        # A nearer measurement may just hide it; NaN / out of frame is unknown.
        votes[ix] += np.abs(delta) <= tol
        contradicted[ix] |= delta > tol
    supported = votes >= min_views
    kept = supported & ~contradicted
    return kept, {"free_space_conflict": int(contradicted.sum()),
                  "unconfirmed": int((~supported & ~contradicted).sum())}


def _local(root, name):
    if Path(name).is_absolute() or not (root / name).resolve().is_relative_to(root.resolve()):
        raise ValueError("Annotation files must be within the reviewed session")
    return root / name


def _id_list(spec, key):
    ids = spec[key]
    if not isinstance(ids, list) or any(type(i) is not int or i < 0 for i in ids) or len(ids) != len(set(ids)):
        raise ValueError(f"{key} must list unique nonnegative integer labels")
    return ids


class Dynamics:
    def __init__(self, reader):
        spec = reader.config.get("dynamics")
        if not isinstance(spec, dict) or not str(spec.get("evidence") or "").strip():
            raise ValueError("Review available instance/motion data and declare dynamics.source and evidence first")
        self.spec, self.root, self.source = spec, reader.root, spec["source"]
        if self.source == "instance_masks":
            self.static, self.dynamic = (_id_list(spec, key) for key in ("static_ids", "dynamic_ids"))
            if not self.static or set(self.static) & set(self.dynamic):
                raise ValueError("Static labels must be explicit and disjoint from dynamic labels")
            if spec["pattern"].format(frame=0) == spec["pattern"].format(frame=1):
                raise ValueError("Instance file pattern must include the frame ID")
        elif self.source == "world_aabbs":
            self.rows = UniqueFrameRows.build(iter_jsonl(_local(self.root, spec["path"])), lambda row: row["frame"]).rows
        elif self.source != "temporal":
            raise ValueError(f"Unsupported dynamics.source: {self.source}; do not silently ignore annotations")

    def annotated_filter(self, i, seconds, projection, world, shape):
        records = []

        def record(obj, pos, kind, n):
            records.append(dict(frame=i, nominal_seconds=seconds, object_id=obj, position_kind=kind,
                                east_m=pos[0], north_m=pos[1], up_m=pos[2], sampled_points=n))

        if self.source == "instance_masks":
            path = _local(self.root, self.spec["pattern"].format(frame=i))
            if not path.is_file():
                raise ValueError(f"Missing instance mask for frame {i}: {path}")
            mask = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
            if mask is None or mask.shape != shape or mask.dtype not in (np.uint8, np.uint16):
                raise ValueError(f"Expected registered single-channel integer depth-sized mask at {path}")
            ids = mask[projection.v, projection.u]
            static, dynamic = np.isin(ids, self.static), np.isin(ids, self.dynamic)
            for obj in np.unique(ids[dynamic]):
                pts = world[ids == obj]
                record(int(obj), pts.mean(0), "visible_surface_centroid", len(pts))
            return static, {"annotated_dynamic": int(dynamic.sum()), "unknown_label": int((~(static | dynamic)).sum())}, records

        row = self.rows.get(i)
        if row is None or not isinstance(row.get("objects"), list):
            raise ValueError(f"No unique reviewed moving-object list for frame {i}; empty lists must be explicit")
        removed, seen = np.zeros(len(world), bool), set()
        for box in row["objects"]:
            obj = frame_id(box["id"])
            lo, hi = (np.asarray(box[key], float) for key in ("min_enu_m", "max_enu_m"))
            if (obj in seen or lo.shape != (3,) or hi.shape != (3,) or
                    not np.isfinite([lo, hi]).all() or (hi < lo).any()):
                raise ValueError(f"Invalid or duplicate dynamic box for object {obj} at frame {i}")
            seen.add(obj)
            inside = ((world >= lo) & (world <= hi)).all(1)
            removed |= inside
            record(obj, (lo + hi) / 2, "annotated_box_center", int(inside.sum()))
        return ~removed, {"annotated_dynamic": int(removed.sum())}, records
