"""Parsing of the text protocols on /status_delta and /drawing_status.

The C++ side of /status_delta is defined in delta_robot/motion_status.hpp.
"""

from __future__ import annotations

from dataclasses import dataclass
import enum
import re


class StatusKind(enum.Enum):
    STARTED = "started"
    DONE = "done"
    FAILED = "failed"
    REJECTED = "rejected"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class DrawingStatus:
    """A /drawing_status message such as ``FAILED: circle - reason``."""

    kind: StatusKind
    shape: str


# float32 millimetres in the workspace are accurate to about 3e-5 mm.
_TARGET_TOLERANCE_MM = 1e-3
_LINE_TARGET = re.compile(r"-> \(([^,]+), ([^,]+), ([^)]+)\)")


def parse_drawing_status(text: str) -> DrawingStatus:
    for kind, prefix in (
        (StatusKind.STARTED, "STARTED:"),
        (StatusKind.DONE, "DONE:"),
        (StatusKind.FAILED, "FAILED:"),
    ):
        if text.startswith(prefix):
            shape = text[len(prefix):].strip().split(" - ", maxsplit=1)[0]
            return DrawingStatus(kind, shape)
    return DrawingStatus(StatusKind.UNKNOWN, "")


def parse_motion_status(text: str) -> StatusKind:
    if text.startswith("DONE"):
        return StatusKind.DONE
    if text.startswith("FAILED:"):
        return StatusKind.FAILED
    if text.startswith("REJECTED:"):
        return StatusKind.REJECTED
    return StatusKind.UNKNOWN


def is_rejected_jog(text: str) -> bool:
    return text.startswith("REJECTED: jog ")


def is_rejected_line(text: str, target_mm: tuple[float, float, float]) -> bool:
    """Whether main_node refused the line command to this target."""
    match = _LINE_TARGET.search(text)
    if not text.startswith("REJECTED: line ") or match is None:
        return False
    return all(
        abs(float(value) - expected) <= _TARGET_TOLERANCE_MM
        for value, expected in zip(match.groups(), target_mm)
    )
