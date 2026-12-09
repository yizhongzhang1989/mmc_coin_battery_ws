"""Readiness is fresh evidence, not elapsed startup time or a running PID."""

import math
import time

from .observations import validate_state


class Readiness:
    def __init__(self, config, mode, *, clock=time.monotonic, wall_clock=time.time):
        self.config, self.mode = config, mode
        self.clock, self.wall_clock = clock, wall_clock
        self.samples = {}

    def receive(self, component, message, *, robot=False):
        self.samples[component] = (self.clock(), message, robot)

    def report(self, stage="all"):
        if stage == "infrastructure":
            return {"status_store": self._one("status_store")}
        ids = ["dashboard"] if stage in {"all", "dashboard"} else []
        if self.config.get("services", {}).get("robot_status_redis", {}).get("enabled", False):
            ids.insert(0, "status_store")
        if stage in {"all", "sensors", "robots"}:
            ids += [s["id"] for s in self.config["sensors"]]
        if stage in {"all", "robots"}:
            ids += [r["id"] for r in self.config["robots"]]
        return {key: self._one(key) for key in ids}

    def _one(self, key):
        sample = self.samples.get(key)
        if sample is None:
            return {"ready": False, "reason": "waiting_for_feedback"}
        received, message, robot = sample
        age = self.clock() - received
        timeout = self.config["freshness_s"]
        if not isinstance(message, dict):
            return {"ready": False, "reason": "invalid_feedback"}
        if robot:
            if validate_state(message):
                return {"ready": False, "reason": "invalid_robot_feedback"}
            age += message["feedback_age"]
            ready = message["connected"] and not message["errors"]
            reason = "connected" if ready else "controller_disconnected_or_fault"
        else:
            timestamp = message.get("received_unix")
            if type(timestamp) not in (int, float):
                return {"ready": False, "reason": "invalid_timestamp"}
            source_age = self.wall_clock() - timestamp
            if not math.isfinite(source_age) or source_age < -0.5 or source_age >= timeout:
                return {"ready": False, "reason": "stale_source"}
            ready = message.get("ready") is True and message.get("mode") == self.mode
            reason = "ready" if ready else "waiting_for_component"
        if not 0 <= age < timeout:
            ready, reason = False, "stale_feedback"
        return {"ready": bool(ready), "reason": reason, "age_s": max(0.0, age)}

    def ready(self, stage):
        return all(s["ready"] for s in self.report(stage).values())
