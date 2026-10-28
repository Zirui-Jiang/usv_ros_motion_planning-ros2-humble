"""0052/0053 business objects and field checks shared by the LaDDS task parsers."""

from __future__ import annotations

import math


KNOT_TO_METRES_PER_SECOND = 1852.0 / 3600.0


# 0052 完成回报：航线号取自下发报文，完成码为 1（航路到达）。
def make_completion(leg) -> dict:
    """Build the documented bare 0052 completion business object."""
    return {"travelId": leg.travel_id, "taskFinish": getattr(leg, "task_finish", 1)}


# 0053 任务执行情况：航线号取自下发报文，taskIndex 为已抵达的航点数。
def make_progress(leg, task_index: int) -> dict:
    """Build the bare 0053 business object.

    ``taskIndex`` 0 means the first point is not reached yet; N means point N
    was reached and the boat heads to point N + 1 (N = count at the final one).
    """
    if type(task_index) is not int or task_index < 0:
        raise ValueError("taskIndex must be a non-negative integer")
    return {"travelId": leg.travel_id, "taskIndex": task_index}


def _required(mapping: dict, name: str):
    try:
        return mapping[name]
    except KeyError as exc:
        raise ValueError(f"missing required field: {name}") from exc


def _require_exact_integer(name: str, value: object) -> None:
    if type(value) is not int:
        raise ValueError(f"{name} must be an integer")


def _require_finite_number(name: str, value: object) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    try:
        converted = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{name} must be finite") from exc
    if not math.isfinite(converted):
        raise ValueError(f"{name} must be finite")
    return converted
