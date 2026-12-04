import io
from unittest.mock import patch

import pytest
from station_runtime.ros_legacy_feedback import read_json


def test_legacy_observer_only_reads_loopback_state_and_info():
    with patch(
        "station_runtime.ros_legacy_feedback.urlopen", return_value=io.BytesIO(b'{"mode":"fault"}')
    ) as request:
        assert read_json(8091, "state")["mode"] == "fault"
        request.assert_called_once_with("http://127.0.0.1:8091/api/state", timeout=0.15)
    with patch("station_runtime.ros_legacy_feedback.urlopen") as request:
        for operation in ["enable", "stop", "control/acquire", "../enable"]:
            with pytest.raises(ValueError):
                read_json(8091, operation)
        request.assert_not_called()
