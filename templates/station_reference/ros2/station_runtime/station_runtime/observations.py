"""Receive-side liveness for diagnostics, never a motion authorization."""

import math
import time
from typing import Callable


def validate_state(state: object) -> str | None:
    if not isinstance(state, dict):
        return "state must be an object"
    if type(state.get("connected")) is not bool:
        return "missing/invalid connected"
    if not isinstance(state.get("errors"), list):
        return "missing/invalid errors"
    age = state.get("feedback_age")
    if type(age) not in (int, float) or not math.isfinite(age) or age < 0:
        return "missing/invalid feedback_age"
    names = state.get("joint_names")
    if (
        not isinstance(names, list)
        or not names
        or any(not isinstance(name, str) or not name for name in names)
        or len(set(names)) != len(names)
    ):
        return "missing/invalid joint_names"
    for key in ("positions", "velocities", "efforts"):
        values = state.get(key)
        if (
            not isinstance(values, list)
            or len(values) != len(names)
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)
        ):
            return f"missing/invalid {key}"
    return None


class ObservationStore:
    def __init__(self, robot_ids: tuple[str, ...], clock: Callable[[], float] = time.monotonic):
        self._clock = clock
        self._samples = dict.fromkeys(robot_ids)

    def receive(self, robot_id: str, state: object) -> None:
        if robot_id not in self._samples:
            raise KeyError(robot_id)
        error = validate_state(state)
        diagnostic = (
            None
            if error
            else {
                "connected": state["connected"],
                "errors": list(state["errors"]),
                "feedback_age": state["feedback_age"],
            }
        )
        self._samples[robot_id] = (self._clock(), diagnostic, error)

    def report(self, timeout: float) -> dict:
        now = self._clock()
        report = {}
        for robot_id, sample in self._samples.items():
            if sample is None:
                report[robot_id] = {"ok": False, "reason": "NO_FEEDBACK"}
                continue
            received, state, error = sample
            if error:
                report[robot_id] = {"ok": False, "reason": "INVALID_FEEDBACK", "detail": error}
                continue
            age = max(0.0, now - received) + state["feedback_age"]
            reason = "OK"
            if age >= timeout:
                reason = "STALE_FEEDBACK"
            elif not state["connected"]:
                reason = "DISCONNECTED"
            elif state["errors"]:
                reason = "CONTROLLER_ERROR"
            report[robot_id] = {"ok": reason == "OK", "reason": reason, "age_s": age}
        return report


def mock_state() -> dict:
    """Diagnostic fixture only; deliberately carries no motion-ready assertion."""
    return {
        "connected": True,
        "errors": [],
        "feedback_age": 0.0,
        "joint_names": ["mock_joint"],
        "positions": [0.0],
        "velocities": [0.0],
        "efforts": [0.0],
    }
