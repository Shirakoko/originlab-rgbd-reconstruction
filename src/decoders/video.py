"""Decode frames in display order. Ordinals, not packet indices, are join keys."""

from contextlib import contextmanager
from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path

import av
import numpy as np


@dataclass(frozen=True)
class FrameTiming:
    index: int
    pts: int | None
    time_base: Fraction | None
    corrupt: bool

    @property
    def pts_seconds(self) -> float | None:
        return float(self.pts * self.time_base) if self.pts is not None and self.time_base else None


def timing(index: int, frame: av.VideoFrame) -> FrameTiming:
    return FrameTiming(index, frame.pts, frame.time_base, frame.is_corrupt)


def pixels(frame: av.VideoFrame, fmt: str) -> np.ndarray:
    return frame.to_ndarray(format=fmt)


class VideoSource:
    def __init__(self, path: Path, *, demuxer: str | None = None, codec: str | None = None):
        self.path = path
        self.demuxer = demuxer
        self.codec = codec
        self._reader = None
        self._index = -1
        self._last = None
        self._exhausted = False

    @contextmanager
    def open(self):
        with av.open(str(self.path), format=self.demuxer) as container:
            streams = container.streams.video
            if len(streams) != 1:
                raise ValueError(f"{self.path}: expected a single video stream, found {len(streams)}")
            stream = streams[0]
            if self.codec and stream.codec_context.name != self.codec:
                raise ValueError(f"{self.path}: expected {self.codec}, got {stream.codec_context.name}")
            yield container, stream

    def describe(self) -> dict:
        with self.open() as (container, stream):
            codec = stream.codec_context
            frame = next(container.decode(stream), None)
            return {
                "codec": codec.name, "demuxer": container.format.name,
                "reported_frames": stream.frames or None,
                "container_rate": str(stream.average_rate) if stream.average_rate else None,
                "container_time_base": str(stream.time_base) if stream.time_base else None,
                "first_frame": None if frame is None else {
                    "width": frame.width, "height": frame.height, "pixel_format": frame.format.name,
                    "color_range_code": int(frame.color_range), "pts": frame.pts,
                },
            }

    def iter_frames(self):
        with self.open() as (container, stream):
            for index, frame in enumerate(container.decode(stream)):
                yield timing(index, frame), frame

    def get(self, index: int) -> tuple[FrameTiming, av.VideoFrame]:
        # Sequential calls are cheap. Earlier ordinals restart from zero rather than
        # estimating a frame number from a seek timestamp, including for raw HEVC.
        if index < 0:
            raise IndexError(index)
        if index < self._index:
            self.close()
        if self._exhausted:
            raise IndexError(f"{self.path}: no decoded frame at index {index}")
        if self._reader is None:
            self._reader = self.iter_frames()
        while self._index < index:
            try:
                self._last = next(self._reader)
            except StopIteration:
                self._exhausted = True
                raise IndexError(f"{self.path}: no decoded frame at index {index}") from None
            self._index += 1
        return self._last

    def close(self):
        if self._reader is not None:
            self._reader.close()
        self._reader = None
        self._last = None
        self._index = -1
        self._exhausted = False
