import json
import os
import signal
import sys
import time

import pytest
from station_runtime.diagnostic_process import FiniteDiagnosticProcess


def recorder(tmp_path, body, **kwargs):
    report = tmp_path / "recording" / "report.json"
    script = "\n".join(
        [
            "import json, os, signal, sys, time",
            "from pathlib import Path",
            f"report = Path({str(report)!r})",
            "report.parent.mkdir(parents=True)",
            "def save(status):",
            "    temp = report.with_suffix('.tmp')",
            "    temp.write_text(json.dumps({'status': status}))",
            "    temp.replace(report)",
            body,
        ]
    )
    return FiniteDiagnosticProcess(
        [sys.executable, "-c", script],
        report_path=report,
        log_path=tmp_path / "diagnostic.log",
        startup_timeout_s=kwargs.pop("startup_timeout_s", 1),
        max_runtime_s=kwargs.pop("max_runtime_s", 2),
        cleanup_timeout_s=kwargs.pop("cleanup_timeout_s", 0.2),
        **kwargs,
    )


def test_construction_does_not_start_or_create_output(tmp_path):
    child = recorder(tmp_path, "raise AssertionError('must not run')")
    assert child.process is None and not list(tmp_path.iterdir())
    assert child.finish()["status"] == "not_started"


def test_primary_failure_keeps_late_diagnostic_frames_and_original_error(tmp_path):
    body = """
save('observing')
time.sleep(.25)
(report.parent / 'late-frame').write_text(str(time.monotonic()))
save('observed')
"""
    child = recorder(tmp_path, body)
    with pytest.raises(ValueError, match="original primary failure"):
        with child:
            primary_failed = time.monotonic()
            assert os.getsid(child.process.pid) == child.process.pid != os.getsid(0)
            raise ValueError("original primary failure")
    assert child.result["status"] == "completed" and child.result["returncode"] == 0
    assert float((child.report_path.parent / "late-frame").read_text()) > primary_failed
    assert child.result["signals"] == [] and child.result["motion_authorized"] is False


@pytest.mark.parametrize(
    "tail",
    ["save('observed'); sys.exit(73)", "save('observing')", "report.unlink()"],
)
def test_exit_or_report_failure_cannot_complete_a_successful_primary(tmp_path, tail):
    child = recorder(tmp_path, "save('observing'); time.sleep(.15); " + tail)
    with pytest.raises(RuntimeError, match="did not complete"):
        with child:
            pass
    assert child.result["status"] == "failed"


def test_primary_failure_is_not_replaced_by_diagnostic_failure(tmp_path):
    child = recorder(tmp_path, "save('observing'); time.sleep(.15); sys.exit(73)")
    with pytest.raises(ValueError, match="primary"):
        with child:
            raise ValueError("primary")
    assert child.result["status"] == "failed" and child.result["returncode"] == 73


def test_deadline_runs_during_primary_and_signals_only_owned_child_once(tmp_path):
    body = """
def interrupted(signum, frame):
    with (report.parent / 'signals').open('a') as stream:
        stream.write(str(signum) + '\\n')
signal.signal(signal.SIGINT, interrupted)
save('observing')
time.sleep(.85)
save('observed')
"""
    child = recorder(tmp_path, body, startup_timeout_s=0.25, max_runtime_s=0.3)
    child.start().wait_ready()
    try:
        # No finish() call yet: the independent watcher must enforce the deadline.
        time.sleep(0.6)
        assert child.process.poll() is None
        assert child.finish()["status"] == "still_running"
        assert child.finish()["status"] == "still_running"
        assert (child.report_path.parent / "signals").read_text().splitlines() == [
            str(int(signal.SIGINT))
        ]
        assert len(child.result["signals"]) == 1
        child.process.wait(timeout=2)
        assert child.finish()["status"] == "failed"
        assert child.result["returncode"] == 0 and len(child.result["signals"]) == 1
    finally:
        child.process.wait(timeout=2)


def test_startup_timeout_never_enters_primary_even_if_recorder_finishes(tmp_path):
    child = recorder(
        tmp_path,
        "save('starting'); time.sleep(.3); save('observed')",
        startup_timeout_s=0.1,
    )
    with pytest.raises(TimeoutError, match="readiness"):
        with child:
            pytest.fail("primary must not start")
    assert child.result["status"] == "failed" and child.result["recorder_status"] == "observed"
    assert child.finish()["status"] == "failed"


@pytest.mark.parametrize("existing", ["report", "log"])
def test_stale_artifact_is_rejected_without_starting_a_child(tmp_path, existing):
    child = recorder(tmp_path, "raise AssertionError('must not run')")
    path = child.report_path if existing == "report" else child.log_path
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"status": "observing"}))
    with pytest.raises(FileExistsError):
        child.start()
    assert child.process is None


def test_spawn_failure_is_not_retried(tmp_path):
    child = recorder(tmp_path, "pass")
    child.command = [str(tmp_path / "missing-executable")]
    with pytest.raises(FileNotFoundError):
        child.start()
    assert child.finish()["status"] == "failed"
    with pytest.raises(RuntimeError, match="restarted"):
        child.start()


@pytest.mark.parametrize("value", [0, -1, float("inf"), float("nan"), True, 661])
def test_runtime_must_be_explicitly_finite(tmp_path, value):
    with pytest.raises(ValueError, match="runtime"):
        recorder(tmp_path, "pass", max_runtime_s=value)
    assert not list(tmp_path.iterdir())
