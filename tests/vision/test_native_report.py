"""Station/native-vision integration without a robot application checkout."""

import json
import subprocess
import sys

import pytest
from mmc_coin_battery_station.calibration.report import export_reports
from mmc_coin_battery_station.calibration.solve import load_samples, split_samples


@pytest.mark.parametrize("module", ["solve", "report"])
def test_offline_entrypoints_load_with_current_vision_api(module):
    result = subprocess.run(
        [sys.executable, "-m", "mmc_coin_battery_station.calibration." + module, "--help"],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr


def test_explicit_splits_survive_loading_and_do_not_use_the_old_id_rule(tmp_path):
    samples = [{"id": f"view-{i}", "cameras": {}} for i in range(36)]
    points = [
        {"id": s["id"], "split": "fit" if i < 30 else "validation"} for i, s in enumerate(samples)
    ]
    (tmp_path / "report.json").write_text(
        json.dumps({"samples": samples, "plan": {"frames": {}, "waypoints": points}})
    )
    loaded, _ = load_samples([tmp_path])
    fit, held = split_samples(loaded)
    assert len(fit) == 30 and len(held) == 6
    assert {s["id"] for s in held} == {f"view-{i}" for i in range(30, 36)}
    loaded[0].pop("split")
    with pytest.raises(ValueError, match="every sample"):
        split_samples(loaded)


def test_station_report_rejects_mismatched_native_results_before_output(tmp_path):
    import numpy as np

    matrix = np.eye(3).tolist()
    transform = np.eye(4).tolist()
    data = {
        "fit_ids": ["p000"],
        "held_out_ids": ["p005"],
        "wrist_intrinsics": {"camera_matrix": matrix},
        "hand_eye": {"cam2end_matrix": transform},
    }
    (tmp_path / "result.json").write_text(json.dumps(data))
    (tmp_path / "upstream-intrinsics.json").write_text(
        json.dumps(
            {"image_paths": ["p000-a00-wrist.png"], "camera_matrix": (np.eye(3) * 2).tolist()}
        )
    )
    (tmp_path / "upstream-handeye.json").write_text(
        json.dumps({"image_paths": ["p000-a00-wrist.png"], "cam2end_matrix": transform})
    )
    output = tmp_path / "report"
    with pytest.raises(ValueError, match="differs from station"):
        export_reports(tmp_path, output, "unused-toolkit")
    assert not output.exists()
