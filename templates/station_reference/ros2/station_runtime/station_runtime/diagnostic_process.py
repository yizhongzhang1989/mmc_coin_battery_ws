"""Finite, independently owned diagnostic subprocesses for explicit experiments.

The caller must supply a read-only recorder. This helper does not grant motion
authority or manage robot control, leases, recovery, or an executor's outcome.
"""

import json
import math
import signal
import subprocess
import threading
import time
from pathlib import Path


class FiniteDiagnosticProcess:
    """Keep diagnostic evidence running through a primary operation's failure.

    Construction is inert. Entering explicitly starts one child in a separate
    session and waits for its new report to say ``observing``. Exiting waits for
    its own deadline, even when the primary operation raised. A deadline sends
    SIGINT once; a child that outlives cleanup remains reported as still_running.
    No retry, repeated signal, process-group signal, or forced kill is performed.
    """

    def __init__(
        self,
        command,
        *,
        report_path,
        log_path,
        startup_timeout_s=15,
        max_runtime_s=180,
        cleanup_timeout_s=15,
    ):
        if (
            not isinstance(command, (list, tuple))
            or not command
            or any(not isinstance(arg, str) or not arg or "\0" in arg for arg in command)
        ):
            raise ValueError("diagnostic command must be a nonempty argv sequence")
        for name, value, limit in [
            ("startup timeout", startup_timeout_s, 60),
            ("runtime", max_runtime_s, 660),
            ("cleanup timeout", cleanup_timeout_s, 30),
        ]:
            if isinstance(value, bool) or not math.isfinite(value) or not 0 < value <= limit:
                raise ValueError(f"diagnostic {name} must be within 0..{limit} seconds")
        if startup_timeout_s > max_runtime_s:
            raise ValueError("diagnostic startup timeout exceeds runtime")
        self.command = list(command)
        self.report_path, self.log_path = Path(report_path), Path(log_path)
        if self.report_path.absolute() == self.log_path.absolute():
            raise ValueError("diagnostic report and log must differ")
        self.startup_timeout_s = startup_timeout_s
        self.max_runtime_s = max_runtime_s
        self.cleanup_timeout_s = cleanup_timeout_s
        self.process = None
        self.started = None
        self.interrupted = None
        self.watcher = None
        self._result_lock = threading.Lock()
        self.result = {"status": "not_started", "signals": [], "motion_authorized": False}

    def _report(self):
        try:
            value = json.loads(self.report_path.read_text())
            return value if isinstance(value, dict) else None
        except (OSError, ValueError):
            return None

    def start(self):
        if self.started is not None:
            raise RuntimeError("diagnostic process cannot be restarted")
        if self.report_path.exists() or self.log_path.exists():
            raise FileExistsError("diagnostic report or log already exists")
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.started = time.monotonic()
        self.result.update(status="starting", started_monotonic=self.started)
        try:
            with self.log_path.open("x") as log:
                self.process = subprocess.Popen(
                    self.command,
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            self.result["pid"] = self.process.pid
            self.watcher = threading.Thread(target=self._watch, daemon=True)
            self.watcher.start()
        except BaseException as exc:
            self.result.update(status="failed", error=repr(exc))
            raise
        return self

    def wait_ready(self):
        if self.process is None:
            raise RuntimeError("diagnostic process was not started")
        deadline = self.started + self.startup_timeout_s
        while True:
            if self.process.poll() is not None:
                raise RuntimeError("diagnostic process exited before readiness")
            if time.monotonic() >= deadline:
                raise TimeoutError("diagnostic readiness deadline exceeded")
            report = self._report()
            if report is not None and report.get("status") == "observing":
                with self._result_lock:
                    if self.result["status"] not in ("starting", "observing"):
                        raise RuntimeError("diagnostic process ended during readiness")
                    self.result.update(status="observing", ready_monotonic=time.monotonic())
                return self
            time.sleep(min(0.02, max(0, deadline - time.monotonic())))

    def _watch(self):
        try:
            self._wait_for_exit()
        except BaseException as exc:
            self.result.update(
                status="still_running" if self.process.poll() is None else "failed",
                watcher_error=repr(exc),
            )

    def _wait_for_exit(self):
        deadline = self.started + self.max_runtime_s
        if self.process.poll() is None:
            try:
                self.process.wait(timeout=max(0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                if self.interrupted is None:
                    self.interrupted = time.monotonic()
                    self.result["signals"].append(
                        {"signal": int(signal.SIGINT), "monotonic": self.interrupted}
                    )
                    try:
                        self.process.send_signal(signal.SIGINT)
                    except ProcessLookupError:
                        pass
                try:
                    self.process.wait(
                        timeout=max(0, self.interrupted + self.cleanup_timeout_s - time.monotonic())
                    )
                except subprocess.TimeoutExpired:
                    self.result.update(status="still_running", returncode=None)
                    return
        self._record_exit()

    def _record_exit(self):
        code, report = self.process.returncode, self._report()
        completed = (
            code == 0
            and report is not None
            and report.get("status") == "observed"
            and "startup_error" not in self.result
            and "watcher_error" not in self.result
        )
        with self._result_lock:
            self.result.update(
                status="completed" if completed and self.interrupted is None else "failed",
                returncode=code,
                recorder_status=report.get("status") if report is not None else None,
                ended_monotonic=time.monotonic(),
            )

    def finish(self):
        if self.watcher is not None:
            self.watcher.join()
            # A child that ignored the only signal can exit after the watcher's
            # finite cleanup window. Reconcile it without sending another signal.
            if self.result["status"] == "still_running" and self.process.poll() is not None:
                self._record_exit()
        return self.result

    def __enter__(self):
        self.start()
        try:
            return self.wait_ready()
        except BaseException as exc:
            self.result["startup_error"] = repr(exc)
            self.finish()
            # A recorder that eventually completes did not make startup succeed.
            if self.result["status"] == "completed":
                self.result["status"] = "failed"
            raise

    def __exit__(self, exc_type, exc_value, traceback):
        result = self.finish()
        if exc_type is None and result["status"] != "completed":
            raise RuntimeError(f"diagnostic recording did not complete: {result['status']}")
        return False
