"""Explicit field maps: the public card does not publish nested schemas."""

import json
import math
from dataclasses import dataclass
from pathlib import Path

import yaml


def read_json(path: Path) -> dict:
    with path.open(encoding="utf-8-sig") as file:
        obj = json.load(file)
    if not isinstance(obj, dict):
        raise ValueError(f"{path}: expected a JSON object")
    return obj


def iter_jsonl(path: Path):
    with path.open(encoding="utf-8-sig") as file:
        for line_no, line in enumerate(file, 1):
            try:
                obj = json.loads(line)
                if not isinstance(obj, dict):
                    raise ValueError("expected a JSON object")
            except ValueError as exc:
                raise ValueError(f"{path}:{line_no}: {exc}") from exc
            yield obj


def field(obj: dict, path: list[str]):
    if not isinstance(path, list) or not path or not all(isinstance(key, str) and key for key in path):
        raise ValueError(f"Field path must be a nonempty list of keys: {path!r}")
    result = obj
    for key in path:
        if not isinstance(result, dict) or key not in result:
            raise ValueError(f"Missing field {'.'.join(path)}")
        result = result[key]
    return result


def value(spec: dict, obj: dict):
    if set(spec) == {"value"}:
        return spec["value"]
    if set(spec) == {"path"}:
        return field(obj, spec["path"])
    raise ValueError("A value spec needs exactly one of 'path' or 'value'")


def frame_id(item) -> int:
    if type(item) is not int or item < 0:
        raise ValueError(f"Expected nonnegative integer frame index: {item!r}")
    return item


def number(item) -> float:
    if type(item) not in (int, float) or not math.isfinite(item):
        raise ValueError(f"Expected finite number: {item!r}")
    return float(item)


def load_schema(path: Path) -> dict:
    with path.open(encoding="utf-8-sig") as stream:
        try:
            config = yaml.safe_load(stream)
        except yaml.YAMLError as exc:
            raise ValueError(f"Invalid YAML field map {path}: {exc}") from exc
    if not isinstance(config, dict) or config.get("schema_version") != 1:
        raise ValueError("Expected a field map with schema_version: 1")
    if not isinstance(config.get("evidence"), str) or not config["evidence"].strip():
        raise ValueError("Record the evidence for this field map")
    if config["depth"]["encoding"] != "readme_log2_gray16":
        raise ValueError("Unsupported depth transform; verify the decode contract")
    return config


@dataclass
class UniqueFrameRows:
    rows: dict
    duplicate_ids: set
    record_count: int

    @classmethod
    def build(cls, rows, get_id):
        index, duplicates, count = {}, set(), 0
        for row in rows:
            count += 1
            key = frame_id(get_id(row))
            if key in index or key in duplicates:
                duplicates.add(key)
                index.pop(key, None)
            else:
                index[key] = row
        return cls(index, duplicates, count)
