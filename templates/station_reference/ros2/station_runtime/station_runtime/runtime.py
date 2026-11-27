"""Synchronous, read-only task dispatch reference. No production scheduler yet."""

import json
import uuid
from collections import OrderedDict
from dataclasses import asdict, dataclass

from .config import StationConfig
from .observations import ObservationStore, mock_state


@dataclass(frozen=True)
class TaskSpec:
    name: str
    implemented: bool
    description: str


class StationRuntime:
    def __init__(self, config: StationConfig, tasks: tuple[TaskSpec, ...], observations=None):
        self.config = config
        self.tasks = {task.name: task for task in tasks}
        if "self_check" not in self.tasks or not self.tasks["self_check"].implemented:
            raise ValueError("self_check must be registered")
        if any(t.implemented and t.name != "self_check" for t in tasks):
            raise ValueError("this reference only implements self_check")
        self.observations = observations or ObservationStore(
            tuple(r.robot_id for r in config.robots)
        )
        self._results = OrderedDict()
        self.last_result = None

    def catalog(self) -> list[dict]:
        return [asdict(task) for task in self.tasks.values()]

    def status(self) -> dict:
        if self.config.mode == "mock":
            for robot in self.config.robots:
                self.observations.receive(robot.robot_id, mock_state())
        robots = self.observations.report(self.config.feedback_timeout_s)
        return {
            "schema_version": 1,
            "station_id": self.config.station_id,
            "mode": self.config.mode,
            "motion_enabled": False,
            "diagnostics_ok": all(r["ok"] for r in robots.values()),
            "robots": robots,
            "last_result": self.last_result,
        }

    def execute(self, task: str, request_id: str | None = None) -> dict:
        request_id = request_id if request_id is not None else str(uuid.uuid4())
        if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 128:
            raise ValueError("request_id must contain 1..128 characters")
        if request_id in self._results:
            previous = self._results[request_id]
            if previous["task"] != task:
                return self._result(request_id, task, "rejected", "REQUEST_ID_CONFLICT", {})
            return json.loads(json.dumps(previous))
        if task not in self.tasks:
            result = self._result(request_id, task, "rejected", "UNKNOWN_TASK", {})
        elif not self.tasks[task].implemented:
            result = self._result(request_id, task, "rejected", "NOT_IMPLEMENTED", {})
        else:
            report = self.status()
            ok = report["diagnostics_ok"]
            result = self._result(
                request_id,
                task,
                "succeeded" if ok else "failed",
                "OK" if ok else "DIAGNOSTICS_FAILED",
                report["robots"],
            )
        self._results[request_id] = result
        if len(self._results) > 128:
            self._results.popitem(last=False)
        self.last_result = json.loads(json.dumps(result))
        return json.loads(json.dumps(result))

    def _result(self, request_id, task, state, code, details):
        return {
            "schema_version": 1,
            "station_id": self.config.station_id,
            "request_id": request_id,
            "task": task,
            "state": state,
            "code": code,
            "mode": self.config.mode,
            "details": details,
        }
