"""Read the time-stamped gray masks and control frames from a TCR3/TCR4 trace."""

from dataclasses import dataclass
from pathlib import Path
from struct import Struct

import numpy as np

HEADER = Struct("<4s5I4B")
FRAME = np.dtype([
    ("ms", "<u4"), ("left_ticks", "<i4"), ("right_ticks", "<i4"), ("raw_end", "<u4"),
    ("speed", "u1"), ("line", "u1"), ("left_duty", "u1"), ("right_duty", "u1"),
    ("steer", "i1"), ("steer_request", "i1"), ("diff_request", "i1"), ("state", "u1"),
    ("inference_us", "<u2"), ("encoders", "u1"), ("flags", "u1"),
])


@dataclass(frozen=True)
class Trace:
    name: str
    speed: int
    differential: bool
    raw: np.ndarray
    time_us: np.ndarray
    frames: np.ndarray

    def grid(self):
        """Resample by holding the last available mask, with a validity flag for gaps."""
        time = np.arange(0, self.time_us[-1] + 1, 1000)
        source = np.searchsorted(self.time_us, time, side="right") - 1
        return self.raw[source], time - self.time_us[source] <= 2000


def load(path: Path):
    data = path.read_bytes()
    magic, _, _, count, frames, _, _, differential, speed, frame_size = HEADER.unpack_from(data)
    offset = HEADER.size + 4 * count
    if (magic not in (b"TCR3", b"TCR4") or frame_size != FRAME.itemsize or
            len(data) != offset + frames * frame_size or not count or not frames):
        raise ValueError(f"Invalid or unsupported trace: {path}")
    samples = np.frombuffer(data, dtype="<u4", count=count, offset=HEADER.size)
    control = np.frombuffer(data, dtype=FRAME, count=frames, offset=offset)
    if np.any(control["raw_end"] > count) or np.any(control["raw_end"][1:] < control["raw_end"][:-1]):
        raise ValueError(f"Invalid raw sample index: {path}")
    return Trace(path.stem, speed, bool(differential), samples.astype(np.uint8),
                 (samples >> 8).cumsum(dtype=np.int64), control)
