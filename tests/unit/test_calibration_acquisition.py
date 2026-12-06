import copy
import json
from types import SimpleNamespace

import pytest

pytest.importorskip("industry_cv")
from mmc_coin_battery_station.calibration.acquisition import (  # noqa: E402
    AcquisitionFault,
    Sampler,
    board_displacement,
    validate_plan,
)


def plan():
    pose = {"position": [0.3, 0, 0.05], "orientation": [0, 0, 0, 1]}
    return {
        "schema_version": 1,
        "purpose": "camera_calibration",
        "workspace_min": [0.2, -0.1, 0.02],
        "workspace_max": [0.4, 0.1, 0.1],
        "speed_m_s": 0.01,
        "angular_speed_rad_s": 0.05,
        "start": pose,
        "waypoints": [{"id": "p1", "pose": pose}],
        "frames": {},
    }


def contact_plan():
    p = plan()
    p.update(
        sampling_mode="contact_probe",
        overview_device="test-camera",
        contact={
            "image_size": [1280, 720],
            "moving_roi": [604, 491, 654, 525],
            "fixed_roi": [590, 625, 675, 710],
            "stroke_m": 0.02,
            "speed_m_s": 0.001,
            "trigger_px": 2.5,
            "ceiling_px": 8,
        },
    )
    return p


@pytest.mark.parametrize("value", [1, "true", None])
def test_required_goal_success_is_an_explicit_boolean(value):
    p = plan()
    p["require_goal_success"] = value
    with pytest.raises(ValueError, match="require_goal_success"):
        validate_plan(p)


def test_free_space_observation_monitor_is_explicit_and_preserves_other_limits():
    p = plan()
    p["motor_velocity_limit_rad_s"] = 0.25
    with pytest.raises(ValueError, match="motor velocity limit"):
        validate_plan(p)
    p["stable_observation_envelope"] = {"position_m": 0.01, "angle_rad": 0.05}
    validate_plan(p)
    p["motor_velocity_limit_rad_s"] = 0.251
    with pytest.raises(ValueError, match="motor velocity limit"):
        validate_plan(p)


def test_extended_post_stop_window_cannot_silently_run_without_monitoring():
    p = plan()
    p["post_stop_observation_s"] = 20
    with pytest.raises(ValueError, match="requires a motor monitor"):
        validate_plan(p)
    p["motor_velocity_limit_rad_s"] = 0.15
    assert validate_plan(p)["post_stop_observation_s"] == 20


@pytest.mark.parametrize("value", [True, None, "95", float("nan"), float("inf"), 4, 121])
def test_goal_wait_requires_a_finite_bounded_number(value):
    p = plan()
    p.update(require_goal_success=True, motor_velocity_limit_rad_s=0.15, goal_wait_timeout_s=value)
    with pytest.raises(ValueError, match="goal wait timeout"):
        validate_plan(p)


@pytest.mark.parametrize("missing", ["require_goal_success", "motor_velocity_limit_rad_s"])
def test_extended_wait_requires_measured_goal_and_motor_monitor(missing):
    p = plan()
    p.update(require_goal_success=True, motor_velocity_limit_rad_s=0.15, goal_wait_timeout_s=95)
    p.pop(missing)
    with pytest.raises(ValueError, match="goal wait timeout"):
        validate_plan(p)


@pytest.mark.parametrize(
    "mode", ["contact_probe", "corner_contact", "marker_contact", "visual_refinement"]
)
def test_record_only_wait_option_cannot_extend_contact_or_refinement(mode):
    p = plan()
    p.update(
        sampling_mode=mode,
        require_goal_success=True,
        motor_velocity_limit_rad_s=0.15,
        goal_wait_timeout_s=95,
    )
    with pytest.raises(ValueError, match="goal wait timeout"):
        validate_plan(p)


@pytest.mark.parametrize("wait", [None, 95])
def test_explicit_wait_observes_late_success_without_changing_default_timeout(
    tmp_path, monkeypatch, wait
):
    from mmc_coin_battery_station.calibration import acquisition

    p = plan()
    p.update(require_goal_success=True, motor_velocity_limit_rad_s=0.15)
    if wait is not None:
        p["goal_wait_timeout_s"] = wait
    validate_plan(p)
    clock = [0.0]
    monkeypatch.setattr(acquisition.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(
        acquisition.time, "sleep", lambda seconds: clock.__setitem__(0, clock[0] + seconds)
    )

    class Robot:
        submitted = False

        def movel(self, *_a, **_kw):
            self.submitted = True
            return {"id": "ours", "duration": 0.1}

        def motion(self, _):
            return {"status": "succeeded" if clock[0] >= 40 else "running", "progress": 1}

        def stop(self):
            pytest.fail("stable observations cannot replace required controller completion")

    robot = Robot()
    sampler = Sampler(robot, {}, None, p, tmp_path / "goal-wait")
    sampler.state = lambda: {
        "mode": "movel",
        "motion": {"id": "ours" if robot.submitted else "previous"},
        "tcp_pose": p["start"],
        "velocities": [0] * 6,
    }
    if wait is None:
        with pytest.raises(AcquisitionFault, match="movement timeout"):
            sampler.move(p["start"], "goal")
        assert clock[0] < 36
    else:
        assert sampler.move(p["start"], "goal")["status"] == "succeeded"
        assert 40 <= clock[0] < 41
    assert sampler.report["moves"][0]["goal_wait_timeout_s"] == (35 if wait is None else wait)


@pytest.mark.parametrize(
    "mode", ["contact_probe", "corner_contact", "marker_contact", "visual_refinement"]
)
def test_contact_and_refinement_cannot_use_free_space_velocity_envelope(mode):
    p = plan()
    p.update(sampling_mode=mode, motor_velocity_limit_rad_s=0.25)
    with pytest.raises(ValueError, match="motor velocity limit"):
        validate_plan(p)
    p["stable_observation_envelope"] = {"position_m": 0.01, "angle_rad": 0.05}
    with pytest.raises(ValueError, match="ordinary measured-only"):
        validate_plan(p)


@pytest.mark.parametrize("monitored", [False, True])
def test_required_goal_success_waits_past_stable_observation(tmp_path, monkeypatch, monitored):
    from itertools import count

    from mmc_coin_battery_station.calibration import acquisition, contact

    p = contact_plan() if monitored else plan()
    p["require_goal_success"] = True
    clock = count(0, 0.3)
    monkeypatch.setattr(acquisition.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(acquisition.time, "sleep", lambda _: None)

    class Robot:
        submitted = False
        polls = 0

        def movel(self, *_a, **_kw):
            self.submitted = True
            return {"id": "ours", "duration": 0.1}

        def motion(self, _):
            self.polls += 1
            return {"status": "running" if self.polls < 8 else "succeeded", "progress": 1}

        def stop(self):
            pytest.fail("must not replace required goal completion with a stable-observation stop")

    robot = Robot()
    cls = contact.ContactSampler if monitored else Sampler
    sampler = cls(
        robot, {}, None, p, tmp_path / "required-goal", overview=object() if monitored else None
    )
    pose = copy.deepcopy(p["start"])
    pose["position"][0] += 0.0003
    sampler.state = lambda: {
        "mode": "movel",
        "motion": {"id": "ours" if robot.submitted else "previous"},
        "tcp_pose": pose,
        "velocities": [0] * 6,
    }
    if monitored:
        sampler.snapshot = lambda *_a: (
            None,
            {"after": sampler.state(), "spring": {"compression_px": 0}},
        )
        result = sampler.monitored_move(p["start"], "goal", object(), descent=False)
        assert result["final_result"]["status"] == "succeeded"
    else:
        assert sampler.move(p["start"], "goal")["status"] == "succeeded"
    assert robot.polls == 8


def test_required_goal_never_overrides_visual_contact_stop(tmp_path, monkeypatch):
    from mmc_coin_battery_station.calibration import contact

    p = contact_plan()
    p["require_goal_success"] = True
    stopped = []
    robot = SimpleNamespace(
        movel=lambda *_a, **_kw: {"id": "ours", "duration": 2},
        motion=lambda _: {"status": "cancelled" if stopped else "running", "progress": 0.2},
        stop=lambda: stopped.append(True),
    )
    sampler = contact.ContactSampler(
        robot, {}, None, p, tmp_path / "contact-priority", overview=object()
    )
    sampler.state = lambda: {"motion": {"id": "previous"}}
    sampler.snapshot = lambda *_a: (
        None,
        {
            "after": {"motion": {"id": "ours"}, "tcp_pose": p["start"], "velocities": [0] * 6},
            "spring": {"compression_px": 3},
        },
    )
    monkeypatch.setattr(contact.time, "sleep", lambda _: None)
    result = sampler.monitored_move(p["start"], "contact", object(), descent=True)
    assert stopped == [True] and result["visual_contact_stop"]


@pytest.mark.parametrize("monitored,wait", [(False, None), (True, None), (False, 95)])
def test_required_goal_preserves_controller_failure_without_retry(
    tmp_path, monkeypatch, monitored, wait
):
    from mmc_coin_battery_station.calibration import acquisition, contact

    p = contact_plan() if monitored else plan()
    p["require_goal_success"] = True
    if wait is not None:
        p.update(goal_wait_timeout_s=wait, motor_velocity_limit_rad_s=0.15)
    failure = {
        "id": "ours",
        "status": "aborted",
        "progress": 1,
        "error": "goal tracking error on joint5",
        "tcp_position_error": 0.0011,
    }
    submitted = []

    def movel(*_a, **_kw):
        submitted.append(True)
        return {"id": "ours", "duration": 0.5}

    robot = SimpleNamespace(movel=movel, motion=lambda _: failure)
    cls = contact.ContactSampler if monitored else Sampler
    directory = tmp_path / "failed-goal"
    sampler = cls(robot, {}, None, p, directory, overview=object() if monitored else None)
    sampler.state = lambda: {
        "motion": {"id": "ours" if submitted else "previous"},
        "tcp_pose": p["start"],
        "velocities": [0] * 6,
    }
    sampler.snapshot = lambda *_a: (
        None,
        {"after": sampler.state(), "spring": {"compression_px": 0}},
    )
    monkeypatch.setattr(acquisition.time, "sleep", lambda _: None)
    with pytest.raises(AcquisitionFault):
        if monitored:
            sampler.monitored_move(p["start"], "goal", object(), descent=False)
        else:
            sampler.move(p["start"], "goal")
    record = json.loads((directory / "report.json").read_text())["moves"][0]
    assert record["final_result" if monitored else "result"] == failure
    assert record["measured_pose"] == p["start"]
    assert submitted == [True]


def test_external_capture_controls_are_validated_without_opening_camera():
    p = plan()
    p["overview_capture"] = {
        "width": 3840,
        "height": 2160,
        "exposure_100us": 156,
        "focus_absolute": 20,
    }
    with pytest.raises(ValueError, match="require a device"):
        validate_plan(p)
    p["overview_device"] = "test-camera"
    p["overview_jpeg_quality"] = 95
    validate_plan(p)
    p["overview_capture"]["exposure_100us"] = -1
    with pytest.raises(ValueError, match="manual exposure"):
        validate_plan(p)
    p["overview_capture"] = {"unrecognized": 1}
    with pytest.raises(ValueError, match="unknown external"):
        validate_plan(p)
    p["overview_capture"] = {}
    p["overview_jpeg_quality"] = 101
    with pytest.raises(ValueError, match="JPEG quality"):
        validate_plan(p)


def test_original_camera_controls_are_saved_before_motion_or_cleanup(tmp_path):
    camera = SimpleNamespace(
        exposure_state={"original": [3.0, 78.0], "applied": [1.0, 156.0], "restored": False},
        focus_state={"original": [1.0, 10.0], "applied": [0.0, 20.0], "restored": False},
    )
    directory = tmp_path / "interrupted"
    sampler = Sampler(None, {}, None, plan(), directory, overview=camera)
    camera.exposure_state["original"][1] = 999.0
    camera.focus_state["original"][1] = 99.0
    saved = json.loads((directory / "report.json").read_text())
    assert saved["status"] == "created" and saved["moves"] == []
    assert saved["overview"]["exposure_at_start"]["original"] == [3.0, 78.0]
    assert not saved["overview"]["exposure_at_start"]["restored"]
    assert sampler.report["overview"]["exposure_at_start"]["original"] == [3.0, 78.0]
    assert saved["overview"]["focus_at_start"]["original"] == [1.0, 10.0]
    assert sampler.report["overview"]["focus_at_start"]["original"] == [1.0, 10.0]


def test_contact_rejects_stroke_outside_workspace_or_absent_observer():
    p = contact_plan()
    validate_plan(p)
    p["contact"]["stroke_m"] = 0.04
    with pytest.raises(ValueError, match="stroke outside"):
        validate_plan(p)
    p = contact_plan()
    p.pop("overview_device")
    with pytest.raises(ValueError, match="external observation"):
        validate_plan(p)
    p = contact_plan()
    p["contact"]["rotation_clearance_z"] = 0.04
    with pytest.raises(ValueError, match="rotation clearance"):
        validate_plan(p)
    p["contact"]["rotation_clearance_z"] = 0.06
    validate_plan(p)


def test_contact_reassessment_rejects_transient_stop_despite_old_success_flag():
    from mmc_coin_battery_station.calibration.contact_evidence import qualify_contact, review_config

    def row(sequence, amount):
        return {
            "sequence": sequence,
            "spring": {"compression_px": abs(amount), "relative_translation_px": [0, amount]},
        }

    evidence = {
        "visual_stop": True,
        "contact_observed": True,
        "held": [row(i, -1.0) for i in range(3)],
        "returned": [row(i, 0.1) for i in range(3, 6)],
    }
    config = {"trigger_px": 1.5, "compression_direction": 0}
    assert not qualify_contact(evidence, config)["qualified"]
    evidence["held"] = [row(i, 2.0) for i in range(3)]
    assert not qualify_contact(evidence, config)["qualified"]
    assert qualify_contact(evidence, review_config(config, 1))["qualified"]
    assert config["compression_direction"] == 0
    config["compression_direction"] = 1
    assert qualify_contact(evidence, config)["qualified"]
    evidence["held"] = [row(i, -2.0) for i in range(3)]
    assert not qualify_contact(evidence, config)["qualified"]
    config.update(compression_direction=0, verified_compression_direction=1)
    assert not qualify_contact(evidence, config)["qualified"]
    evidence["held"] = [row(0, 2.0)] * 3
    assert not qualify_contact(evidence, config)["qualified"]


def test_tool_axis_contact_is_downward_short_and_checks_lateral_endpoint():
    import math

    from mmc_coin_battery_station.calibration.contact import probe_direction

    p = contact_plan()
    p["contact"].update(approach_mode="tool_axis", stroke_m=0.008)
    with pytest.raises(ValueError, match="downward"):
        validate_plan(p)
    angle = math.pi - 0.2
    p["start"]["orientation"] = [0, math.sin(angle / 2), 0, math.cos(angle / 2)]
    validate_plan(p)
    direction = probe_direction(p["start"], p["contact"])
    assert direction == pytest.approx([math.sin(0.2), 0, -math.cos(0.2)])
    p["contact"]["stroke_m"] = 0.02
    with pytest.raises(ValueError, match="10 mm"):
        validate_plan(p)
    p["contact"]["stroke_m"] = 0.008
    p["start"]["position"][0] = 0.399
    with pytest.raises(ValueError, match="stroke outside workspace"):
        validate_plan(p)


def test_contact_external_stop_prevents_retraction(tmp_path):
    from mmc_coin_battery_station.calibration.contact import ContactSampler

    class Robot:
        calls = 0

        def movel(self, *_a, **_kw):
            self.calls += 1
            return {"id": "new", "duration": 0.01}

        def motion(self, _):
            return {"status": "cancelled"}

    robot = Robot()
    p = contact_plan()
    sampler = ContactSampler(robot, {}, None, p, tmp_path / "contact-stop", overview=object())
    sampler.state = lambda: {"mode": "idle", "tcp_pose": p["start"], "motion": {"id": "old"}}
    sampler.snapshot = lambda label, *_a: (
        None,
        {
            "spring": {"compression_px": 3 if label.endswith(":descent") else 0},
            "after": {"motion": {"id": "new"}},
        },
    )
    with pytest.raises(AcquisitionFault, match="interrupted"):
        sampler.capture(p["waypoints"][0])
    assert robot.calls == 1
    attempt = sampler.report["contacts"][0]
    assert attempt["phase"] == "descent" and not attempt["contact_observed"]


def test_contact_retraction_failure_retains_held_evidence_without_success(tmp_path, monkeypatch):
    from mmc_coin_battery_station.calibration import contact

    monkeypatch.setattr(contact.time, "sleep", lambda _: None)
    p = contact_plan()

    class Robot:
        def motion(self, _):
            return {"status": "cancelled"}

    sampler = contact.ContactSampler(
        Robot(), {}, None, p, tmp_path / "partial-contact", overview=object()
    )
    sampler.state = lambda: {"mode": "idle", "tcp_pose": p["start"], "motion": {"id": "probe"}}
    sequence = 0

    def snapshot(label, *_):
        nonlocal sequence
        sequence += 1
        return None, {
            "sequence": sequence,
            "spring": {"compression_px": 3 if label.endswith(":held") else 0},
        }

    def move(_pose, _label, _reference, *, descent):
        if not descent:
            raise AcquisitionFault("camera lost during retraction")
        return {
            "command": {"id": "probe"},
            "visual_contact_stop": True,
            "expected_stop_status": "cancelled",
        }

    sampler.snapshot, sampler.monitored_move = snapshot, move
    with pytest.raises(AcquisitionFault, match="camera lost"):
        sampler.capture(p["waypoints"][0])
    attempt = sampler.report["contacts"][0]
    assert attempt["phase"] == "retraction" and attempt["visual_stop"]
    assert len(attempt["held"]) == 8 and not attempt["returned"]
    assert not attempt["contact_observed"]


def test_spring_tracking_distinguishes_compression_from_camera_shift():
    import numpy as np
    from mmc_coin_battery_station.calibration.contact import spring_observation

    image = np.random.default_rng(42).integers(0, 256, (720, 1280, 3), dtype=np.uint8)
    compressed = image.copy()
    compressed[495:529, 604:654] = image[491:525, 604:654]
    result = spring_observation(image, compressed, contact_plan()["contact"])
    assert result["compression_px"] == pytest.approx(4, abs=0.1)
    shifted = np.roll(image, 3, axis=1)
    with pytest.raises(AcquisitionFault, match="fixed tool reference"):
        spring_observation(image, shifted, contact_plan()["contact"])
    compressed[500:534, 604:654] = image[491:525, 604:654]
    with pytest.raises(AcquisitionFault, match="compression ceiling"):
        spring_observation(image, compressed, contact_plan()["contact"])


def test_additional_fixed_reference_cannot_hide_local_change_or_common_camera_shift():
    import numpy as np
    from mmc_coin_battery_station.calibration.contact import spring_observation

    p = contact_plan()
    p["contact"]["fixed_verification_rois"] = [[300, 600, 380, 680]]
    validate_plan(p)
    image = np.random.default_rng(42).integers(0, 256, (720, 1280, 3), dtype=np.uint8)
    compressed = image.copy()
    compressed[495:529, 604:654] = image[491:525, 604:654]
    observed = spring_observation(image, compressed, p["contact"])
    assert observed["compression_px"] == pytest.approx(4, abs=0.1)
    assert len(observed["fixed_verifications"]) == 1
    with pytest.raises(AcquisitionFault, match="fixed tool reference"):
        spring_observation(image, np.roll(compressed, 2, axis=1), p["contact"])
    # Individually sub-threshold shifts in opposite directions still disagree.
    inconsistent = compressed.copy()
    inconsistent[625:710, 591:676] = image[625:710, 590:675]
    inconsistent[600:680, 299:379] = image[600:680, 300:380]
    with pytest.raises(AcquisitionFault, match="regions disagree"):
        spring_observation(image, inconsistent, p["contact"])
    changed = compressed.copy()
    changed[600:680, 300:380] = 127
    with pytest.raises(AcquisitionFault):
        spring_observation(image, changed, p["contact"])


def test_additional_fixed_reference_validates_search_margin_and_duplicates():
    p = contact_plan()
    p["contact"]["fixed_verification_rois"] = [[300, 600, 380, 719]]
    with pytest.raises(ValueError, match="search margin"):
        validate_plan(p)
    p["contact"]["fixed_verification_rois"] = [p["contact"]["fixed_roi"]]
    with pytest.raises(ValueError, match="distinct"):
        validate_plan(p)


def test_static_contact_steps_remain_inside_original_probe_stroke():
    from mmc_coin_battery_station.calibration.contact import additional_hold_target

    p = contact_plan()
    p["start"]["orientation"] = [1, 0, 0, 0]
    p["contact"].update(
        approach_mode="tool_axis",
        stroke_m=0.008,
        verified_compression_direction=1,
        additional_hold_steps_m=[0.0002, 0.0002],
    )
    validate_plan(p)
    current = copy.deepcopy(p["start"])
    current["position"][2] -= 0.007
    target = additional_hold_target(p["start"], current, 0.0002, [0, 0, -1], p)
    assert target["position"][2] == pytest.approx(0.0428)
    commanded = copy.deepcopy(current)
    commanded["position"][2] -= 0.0005
    target = additional_hold_target(
        p["start"], current, 0.0002, [0, 0, -1], p, command_pose=commanded
    )
    assert target["position"][2] == pytest.approx(0.0423)
    commanded["position"][2] -= 0.002
    with pytest.raises(AcquisitionFault, match="too far from measured"):
        additional_hold_target(p["start"], current, 0.0002, [0, 0, -1], p, command_pose=commanded)
    current["position"][2] = 0.0421
    with pytest.raises(AcquisitionFault, match="original bounded probe path"):
        additional_hold_target(p["start"], current, 0.0002, [0, 0, -1], p)
    p["contact"]["additional_hold_steps_m"] = [0.0003]
    with pytest.raises(ValueError, match="at most two steps"):
        validate_plan(p)


def test_static_contact_step_requires_positive_stable_held_images_and_stopping_margin():
    from mmc_coin_battery_station.calibration.contact import additional_hold_skip_reason

    p = contact_plan()
    config = p["contact"] | {"verified_compression_direction": 1}
    held = [
        {
            "sequence": i,
            "spring": {"relative_translation_px": [0, 4]},
            "after": {"mode": "idle", "velocities": [0], "tcp_pose": copy.deepcopy(p["start"])},
        }
        for i in range(3)
    ]
    assert additional_hold_skip_reason(held, config) is None
    held[-1]["spring"]["relative_translation_px"][1] = -4
    assert "signed contact" in additional_hold_skip_reason(held, config)
    held[-1]["spring"]["relative_translation_px"][1] = 6.1
    assert "stopping margin" in additional_hold_skip_reason(held, config)
    held[-1]["spring"]["relative_translation_px"][1] = 4
    held[-1]["after"]["tcp_pose"]["position"][0] += 0.0003
    assert "not stable" in additional_hold_skip_reason(held, config)


def test_external_stop_prevents_an_additional_contact_press(tmp_path):
    from mmc_coin_battery_station.calibration.contact import ContactSampler

    p = contact_plan()
    p["start"]["orientation"] = [1, 0, 0, 0]
    p["contact"].update(
        approach_mode="tool_axis",
        stroke_m=0.008,
        verified_compression_direction=1,
        additional_hold_steps_m=[0.0002],
    )

    class Robot:
        def motion(self, _):
            return {"status": "cancelled"}

    sampler = ContactSampler(Robot(), {}, None, p, tmp_path / "press-stop", overview=object())
    sampler.state = lambda: {"mode": "idle", "motion": {"id": "probe"}}
    # No movement method exists on this client: an interrupted hold cannot press.
    with pytest.raises(AcquisitionFault, match="unexpected probe stop"):
        sampler.additional_holds(
            p["waypoints"][0],
            {"held": []},
            p["start"],
            [0, 0, -1],
            None,
            {"command": {"id": "probe"}, "expected_stop_status": "succeeded"},
        )


@pytest.mark.parametrize(
    "initial_compression,expected_moves,origin",
    [(4.0, 2, "measured"), (6.1, 0, "measured"), (4.0, 2, "commanded")],
)
def test_static_hold_steps_record_levels_or_skip_without_visual_margin(
    tmp_path, monkeypatch, initial_compression, expected_moves, origin
):
    from mmc_coin_battery_station.calibration import contact

    monkeypatch.setattr(contact.time, "sleep", lambda _: None)
    p = contact_plan()
    p["start"]["orientation"] = [1, 0, 0, 0]
    p["contact"].update(
        approach_mode="tool_axis",
        stroke_m=0.008,
        verified_compression_direction=1,
        additional_hold_steps_m=[0.0002, 0.0002],
        additional_hold_origin=origin,
    )

    class Robot:
        def motion(self, _):
            return {"status": "succeeded"}

    state = {
        "mode": "idle",
        "motion": {"id": "initial"},
        "tcp_pose": copy.deepcopy(p["start"]),
        "velocities": [0],
    }
    state["tcp_pose"]["position"][2] -= 0.004
    state["target_tcp_pose"] = copy.deepcopy(state["tcp_pose"])
    state["target_tcp_pose"]["position"][2] -= 0.0005
    sampler = contact.ContactSampler(Robot(), {}, None, p, tmp_path / "levels", overview=object())
    sampler.state = lambda: copy.deepcopy(state)
    moves = []
    sequence = 0

    def snapshot(label, *_):
        nonlocal sequence
        sequence += 1
        return None, {
            "label": label,
            "sequence": sequence,
            "spring": {"relative_translation_px": [0, initial_compression + len(moves)]},
            "after": copy.deepcopy(state),
        }

    def move(target, label, _reference, *, descent, speed_m_s):
        assert not descent and speed_m_s == 0.0001
        moves.append(copy.deepcopy(target))
        state.update(
            tcp_pose=copy.deepcopy(target),
            target_tcp_pose=copy.deepcopy(target),
            motion={"id": label},
        )
        return {"command": {"id": label}, "expected_stop_status": "succeeded"}

    sampler.snapshot, sampler.monitored_move = snapshot, move
    outcome = {"held": [snapshot("initial")[1] for _ in range(3)]}
    sampler.additional_holds(
        p["waypoints"][0],
        outcome,
        p["start"],
        [0, 0, -1],
        None,
        {"command": {"id": "initial"}, "expected_stop_status": "succeeded"},
    )
    assert len(moves) == expected_moves
    if moves:
        expected = [0.0453, 0.0451] if origin == "commanded" else [0.0458, 0.0456]
        assert [p["position"][2] for p in moves] == pytest.approx(expected)
        assert [len(level["held"]) for level in outcome["static_compression_levels"]] == [3, 8, 8]
    else:
        assert "stopping margin" in outcome["additional_holds_skipped"]


def test_spring_direction_requires_observation_and_retraction_cannot_reposition(tmp_path):
    import hashlib

    import numpy as np
    from mmc_coin_battery_station.calibration.contact import spring_observation

    image = np.random.default_rng(42).integers(0, 256, (720, 1280, 3), dtype=np.uint8)
    shifted = image.copy()
    shifted[487:521, 604:654] = image[491:525, 604:654]
    config = contact_plan()["contact"]
    with pytest.raises(AcquisitionFault, match="compression axis"):
        spring_observation(image, shifted, config)
    config["compression_direction"] = -1
    assert spring_observation(image, shifted, config)["compression_px"] == pytest.approx(4, abs=0.1)
    reference = tmp_path / "reference.jpg"
    reference.write_bytes(b"immutable reference test")
    p = contact_plan()
    p["contact"].update(
        retraction_only=True,
        stroke_m=0.003,
        retraction_reference_image=str(reference),
        retraction_reference_sha256=hashlib.sha256(reference.read_bytes()).hexdigest(),
    )
    validate_plan(p)
    p["waypoints"][0]["pose"] = copy.deepcopy(p["start"])
    p["waypoints"][0]["pose"]["position"][0] += 0.001
    with pytest.raises(ValueError, match="reposition"):
        validate_plan(p)
    p["waypoints"][0]["pose"] = p["start"]
    reference.write_bytes(b"replaced reference")
    with pytest.raises(ValueError, match="reference changed"):
        validate_plan(p)


def test_plan_rejects_outside_workspace_and_duplicate_samples():
    p = plan()
    validate_plan(p)
    p["waypoints"].append(copy.deepcopy(p["waypoints"][0]))
    with pytest.raises(ValueError, match="unique"):
        validate_plan(p)
    p = plan()
    p["waypoints"][0]["pose"]["position"][2] = 0
    with pytest.raises(ValueError, match="outside"):
        validate_plan(p)


def test_corner_identity_controls_stability():
    a = {"found": True, "point_ids": [1, 2, 3], "image_points": [[i, i] for i in range(12)]}
    b = copy.deepcopy(a)
    b["point_ids"] = [3, 1, 2]
    b["image_points"] = a["image_points"][8:] + a["image_points"][:8]
    assert board_displacement(a, b) == 0
    b["point_ids"] = [4, 5, 6]
    with pytest.raises(AcquisitionFault, match="identities"):
        board_displacement(a, b)


def test_external_abort_does_not_issue_another_motion(tmp_path):
    class Robot:
        calls = 0

        def movel(self, *_a, **_kw):
            self.calls += 1
            return {"id": "new", "duration": 0.01}

        def motion(self, _):
            return {"status": "aborted", "error": "external stop"}

    robot = Robot()
    sampler = Sampler(robot, {}, None, plan(), tmp_path / "run")
    # A newly started controller legitimately has no historical motion.
    states = iter([{"motion": None}, {"motion": {"id": "new"}}])
    sampler.state = lambda: next(states)
    with pytest.raises(AcquisitionFault, match="external stop"):
        sampler.move(plan()["start"], "sample")
    assert robot.calls == 1


def test_timed_out_motion_request_is_recorded_without_replaying(tmp_path):
    class Robot:
        calls = 0

        def movel(self, *_a, **_kw):
            self.calls += 1
            raise TimeoutError("reply unavailable")

    robot = Robot()
    sampler = Sampler(robot, {}, None, plan(), tmp_path / "timeout")
    sampler.state = lambda: {"motion": {"id": "old"}}
    with pytest.raises(TimeoutError):
        sampler.move(plan()["start"], "sample")
    record = sampler.report["moves"][0]
    assert record["request_status"] == "not_confirmed"
    assert record["target"] == plan()["start"]
    assert "command" not in record and robot.calls == 1


def test_lease_ack_waits_for_matching_ros_publication(tmp_path):
    class Robot:
        calls = 0

        def state(self):
            self.calls += 1
            return {
                "control_lease": {
                    "active": self.calls > 1,
                    "owner": Sampler.owner if self.calls > 1 else None,
                }
            }

    robot = Robot()
    sampler = Sampler(robot, {}, None, plan(), tmp_path / "ack")
    sampler.await_ownership()
    assert robot.calls == 2


def test_sampling_stop_records_error_without_claiming_goal_success(tmp_path, monkeypatch):
    from mmc_coin_battery_station.calibration import acquisition

    measured = copy.deepcopy(plan()["start"])
    measured["position"][0] += 0.001

    class Robot:
        stopped = False

        def movel(self, *_a, **_kw):
            return {"id": "new", "duration": 0.01}

        def motion(self, _):
            return {"status": "running", "progress": 1.0}

        def stop(self):
            self.stopped = True

    robot = Robot()
    sampler = Sampler(robot, {}, None, plan(), tmp_path / "sample-stop")
    states = [{"motion": {"id": "old"}}]

    def state():
        if states:
            return states.pop()
        return {"motion": {"id": "new"}, "tcp_pose": measured, "velocities": [0] * 6}

    sampler.state = state
    clock = iter(np * 0.25 for np in range(100))
    monkeypatch.setattr(acquisition.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(acquisition.time, "sleep", lambda _: None)
    result = sampler.move(plan()["start"], "sample")
    assert robot.stopped
    assert result["target_distance_m"] == pytest.approx(0.001)
    assert "not target accuracy success" in result["result_scope"]


def test_fitting_and_held_out_views_have_disjoint_identities():
    from mmc_coin_battery_station.calibration.solve import split_samples

    samples = [{"id": f"p{i:03}"} for i in range(41)]
    fit, held = split_samples(samples)
    assert len(fit) == 33 and len(held) == 8
    assert not {x["id"] for x in fit} & {x["id"] for x in held}
    with pytest.raises(ValueError, match=">=30"):
        split_samples(samples[:30])


def test_visual_correction_rejects_accumulated_workspace_excursion():
    import numpy as np
    from mmc_coin_battery_station.calibration.visual_refinement import corrected_pose

    p = plan()
    current = copy.deepcopy(p["start"])
    current["position"][0] += 0.0055
    delta = np.eye(4)
    delta[0, 3] = 0.002
    with pytest.raises(AcquisitionFault, match="total excursion"):
        corrected_pose(current, {"tcp_delta": delta}, p["start"], p)
    delta[0, 3] = -0.001
    target = corrected_pose(current, {"tcp_delta": delta}, p["start"], p)
    assert target["position"][0] == pytest.approx(0.3045)


def test_measured_replay_rejects_changed_tool_frame(tmp_path):
    import json

    from mmc_coin_battery_station.calibration.replay import replay_plan

    p = plan()
    measured = copy.deepcopy(p["start"])
    measured["position"][0] += 0.001
    sample = {
        "id": "p000",
        "after": {
            "tcp_pose": measured,
            "positions": [0] * 6,
            "joint_names": [f"j{i}" for i in range(6)],
        },
        "cameras": {},
    }
    directory = tmp_path / "record"
    directory.mkdir()
    (directory / "report.json").write_text(json.dumps({"plan": p, "samples": [sample]}))
    state = {
        "tcp_pose": p["start"],
        "frames": {},
        "mode": "idle",
        "control_lease": {"active": False},
    }
    replay = replay_plan([directory], state)
    assert replay["waypoints"][0]["pose"] == measured
    with pytest.raises(ValueError, match="frames differ"):
        replay_plan([directory], {**state, "frames": {"revision": 1}})


def test_visual_setpoint_integration_removes_static_following_bias():
    import numpy as np
    from mmc_coin_battery_station.calibration.visual_refinement import corrected_pose

    p = plan()
    command = copy.deepcopy(p["start"])
    bias = 0.0015
    for _ in range(7):
        measured = copy.deepcopy(command)
        measured["position"][0] += bias
        error = p["start"]["position"][0] - measured["position"][0]
        delta = np.eye(4)
        delta[0, 3] = 0.7 * error
        command = corrected_pose(
            measured, {"tcp_delta": delta}, p["start"], p, command_pose=command
        )
    assert abs(command["position"][0] + bias - p["start"]["position"][0]) < 1e-6


def test_explicit_visual_budget_remains_finite_and_validates_before_run_creation(tmp_path):
    import numpy as np
    from mmc_coin_battery_station.calibration.visual_refinement import VisualRefinementSampler

    p = plan()
    solution = tmp_path / "solution.json"
    solution.write_text(
        json.dumps(
            {
                "frames": p["frames"],
                "pattern_sha256": "offline",
                "wrist_intrinsics": {},
                "hand_eye": {"cam2end_matrix": np.eye(4).tolist()},
            }
        )
    )
    p.update(
        visual_solution=str(solution),
        visual_targets={"p1": {"board_to_camera": np.eye(4).tolist()}},
        visual_iterations=32,
    )
    toolkit = SimpleNamespace(config_sha256="offline")
    sampler = VisualRefinementSampler(None, {}, toolkit, p, tmp_path / "bounded")
    assert sampler.iterations == 32 and sampler.report["moves"] == []
    for budget in (33, 0, True, 3.5):
        p["visual_iterations"] = budget
        directory = tmp_path / f"invalid-{budget}"
        with pytest.raises(ValueError, match="iteration bound"):
            VisualRefinementSampler(None, {}, toolkit, p, directory)
        assert not directory.exists()


def test_missing_external_observation_stops_before_acquiring_control(tmp_path):
    p = plan()

    class Robot:
        def state(self):
            return {
                "connected": True,
                "enabled": True,
                "command_ready": True,
                "errors": [],
                "feedback_age": 0.01,
                "mode": "idle",
                "frames": p["frames"],
                "tcp_pose": p["start"],
                "gripper": {"connected": True, "width": 0.003},
            }

        def acquire_control(self, *_):
            raise AssertionError("must not acquire control without configured external view")

    class Camera:
        def read(self, **_):
            raise TimeoutError("no fresh frame")

    sampler = Sampler(Robot(), {}, None, p, tmp_path / "stale-overview", overview=Camera())
    with pytest.raises(AcquisitionFault, match="external observation"):
        sampler.run()


def test_read_only_observation_rejects_external_control_without_sending_stop(tmp_path):
    p = plan()
    sampler = Sampler(None, {}, None, p, tmp_path / "observation")
    states = iter(
        [
            {"mode": "idle", "control_lease": {"active": False}, "tcp_pose": p["start"]},
            {"mode": "movel", "control_lease": {"active": True}, "tcp_pose": p["start"]},
        ]
    )
    sampler.state = lambda: next(states)
    with pytest.raises(AcquisitionFault, match="another controller"):
        sampler.observe(3)
    assert sampler.report["hardware_commands_sent"] is False
    assert sampler.report["status"] == "observation_stopped"
    assert not sampler.report["samples"]


def test_repeatability_counts_visits_not_confirmation_frames_and_includes_motion_failure():
    from mmc_coin_battery_station.calibration.repeatability import visits

    p = {
        "waypoints": [{"id": "v1"}, {"id": "v2"}],
        "visual_targets": {"v1": {"source_id": "p005"}, "v2": {"source_id": "p015"}},
    }
    report = {
        "plan": p,
        "samples": [
            {
                "id": f"v1-i{i}",
                "cameras": {"wrist": {"sequence": i + 1, "received_monotonic": i + 2.0}},
            }
            for i in range(2)
        ],
        "visual_refinement": [
            {
                "id": "v1",
                "sample_id": f"v1-i{i}",
                "camera_position_error_m": 0.0001,
                "camera_angle_error_rad": 0.001,
                "converged": i == 1,
            }
            for i in range(2)
        ],
        "moves": [{"id": "v1"}, {"id": "v2"}],
        "error": "controller aborted v2",
    }
    result = visits(report)
    assert len(result) == 2
    assert result[0]["converged"] is True
    assert result[1]["converged"] is False and result[1]["sample"] is None
    report["samples"][1]["cameras"]["wrist"]["sequence"] = 1
    with pytest.raises(ValueError, match="same camera frame"):
        visits(report)


def test_open_loop_repeatability_records_failures_without_claiming_visual_convergence():
    from mmc_coin_battery_station.calibration.repeatability import visits

    p = plan()
    target = copy.deepcopy(p["start"])
    target["position"][0] += 0.01
    p["waypoints"] = [
        {"id": "r1", "reference_id": "a", "pose": target},
        {"id": "r2", "reference_id": "b", "pose": p["start"]},
    ]
    report = {
        "plan": p,
        "initial": {"tcp_pose": p["start"]},
        "samples": [{"id": "r1", "after": {"tcp_pose": target}}],
        "moves": [{"id": "r1"}, {"id": "r2"}],
        "error": "r2 failed",
    }
    rows = visits(report)
    assert len(rows) == 2
    assert rows[0]["sample"]["id"] == "r1" and rows[0]["converged"] is None
    assert rows[0]["independent_return_verified"]
    assert rows[1]["sample"] is None and rows[1]["failure"] == "r2 failed"
    p["waypoints"][1]["pose"] = target
    with pytest.raises(ValueError, match="stationary image"):
        visits(report)


def test_visual_visits_require_measured_departure_despite_distinct_record_ids():
    from mmc_coin_battery_station.calibration.repeatability import visits

    p = plan()
    p["waypoints"] = [{"id": name} for name in ("v1", "v2")]
    p["visual_targets"] = {name: {"source_id": "same-target"} for name in ("v1", "v2")}
    report = {
        "plan": p,
        "initial": {"tcp_pose": p["start"]},
        "samples": [
            {"id": name, "after": {"tcp_pose": copy.deepcopy(p["start"])}} for name in ("v1", "v2")
        ],
        "visual_refinement": [
            {
                "id": name,
                "sample_id": name,
                "converged": False,
                "camera_position_error_m": 0.0002,
                "camera_angle_error_rad": 0,
            }
            for name in ("v1", "v2")
        ],
    }
    assert not any(v["independent_return_verified"] for v in visits(report))
    report["samples"][1]["after"]["tcp_pose"]["position"][0] += 0.01
    rows = visits(report)
    assert not rows[0]["independent_return_verified"] and rows[1]["independent_return_verified"]
    report["samples"][1].pop("after")
    assert not visits(report)[1]["independent_return_verified"]


def test_repeatability_keeps_feedback_experiments_and_iteration_budgets_separate(tmp_path):
    from mmc_coin_battery_station.calibration.repeatability import evaluate

    solution = tmp_path / "solution.json"
    solution.write_text(
        json.dumps(
            {"frames": {}, "wrist_intrinsics": {"camera_matrix": [], "distortion_coefficients": []}}
        )
    )
    directories = []
    for index, (budget, enabled) in enumerate(((16, False), (16, True), (32, True))):
        directory = tmp_path / str(index)
        directory.mkdir()
        p = plan()
        p.update(
            waypoints=[{"id": "v1"}],
            visual_targets={"v1": {"source_id": "same-target"}},
            visual_iterations=budget,
            visual_translation_experiment={"enabled": enabled},
        )
        (directory / "report.json").write_text(
            json.dumps(
                {
                    "plan": p,
                    "settings": {"values": {}},
                    "samples": [],
                    "moves": [{"id": "v1"}],
                    "error": "motion failed before observation",
                }
            )
        )
        directories.append(directory)
    result = evaluate(directories, solution)
    assert len(result["groups"]) == 3 and result["attempted_visits"] == 3
    assert all(g["attempted"] == 1 and not g["sufficient_repetitions"] for g in result["groups"])


def test_motion_observer_only_reads_and_preserves_a_failed_record(tmp_path):
    import json
    import time

    import numpy as np
    from industry_cv import Frame
    from mmc_coin_battery_station.calibration.motion_observation import record

    class Robot:
        # There intentionally are no control methods on this observation client.
        def state(self):
            return {"timestamp": time.time(), "frames": {"revision": 0}}

        def settings(self):
            return {"values": {}}

    class Camera:
        sequence = 0
        fail = False

        def read(self, **_kwargs):
            self.sequence += 1
            if self.fail and self.sequence > 1:
                raise TimeoutError("camera missing")
            return Frame(
                np.zeros((10, 10, 3), np.uint8),
                self.sequence,
                time.time(),
                time.monotonic(),
                1,
            )

    result = record(Robot(), Camera(), tmp_path / "observed", duration_s=0.1)
    assert result["status"] == "observed" and result["hardware_commands_sent"] is False
    assert result["frame_count"] > 0
    failed = Camera()
    failed.fail = True
    with pytest.raises(TimeoutError):
        record(Robot(), failed, tmp_path / "failed", duration_s=0.1)
    failure = json.loads((tmp_path / "failed/report.json").read_text())
    assert failure["status"] == "observation_stopped"
    assert failure["hardware_commands_sent"] is False


@pytest.mark.parametrize("image_format", ["jpeg", "png"])
def test_motion_observer_keeps_bound_images_when_the_controller_reports_a_fault(
    tmp_path, image_format
):
    import hashlib
    import time

    import cv2
    import numpy as np
    from industry_cv import Frame
    from mmc_coin_battery_station.calibration.motion_observation import record

    # A markerless image and an already-faulted controller remain diagnostic
    # evidence. This client deliberately exposes no control or recovery API.
    pixels = np.random.default_rng(17).integers(0, 256, (24, 32, 3), dtype=np.uint8)
    directory = tmp_path / image_format

    class Robot:
        def state(self):
            return {
                "timestamp": time.time(),
                "frames": {"revision": 2},
                "mode": "fault",
                "errors": ["original velocity event"],
                "motion": {"id": "original", "status": "aborted"},
            }

        def settings(self):
            return {"values": {}}

    class Camera:
        topic = "/diagnostic/image_raw"
        health_topic = "/diagnostic/health"
        mode = "hardware"
        sequence = 0

        def read(self, **_kwargs):
            self.sequence += 1
            if self.sequence > 1:
                pending = json.loads((directory / "report.json").read_text())
                assert pending["status"] == "observing"
                assert pending["motion_authorized"] is False
            return Frame(pixels.copy(), self.sequence, time.time(), time.monotonic(), 7)

    result = record(
        Robot(),
        Camera(),
        directory,
        duration_s=0.12,
        frame_interval_s=0.05,
        image_format=image_format,
    )
    frames = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
    assert len(frames) >= 2
    assert result["status"] == "observed" and result["frame_count"] == len(frames)
    assert result["hardware_commands_sent"] is result["motion_authorized"] is False
    assert result["lossless_images"] is (image_format == "png")
    for frame in frames:
        path = directory / frame["image"]
        assert hashlib.sha256(path.read_bytes()).hexdigest() == frame["sha256"]
        assert frame["source"] == {
            "image_topic": Camera.topic,
            "health_topic": Camera.health_topic,
            "mode": "hardware",
        }
        assert frame["connection_id"] == 7
        assert frame["before"]["mode"] == frame["after"]["mode"] == "fault"
        assert frame["after"]["motion"]["status"] == "aborted"
        if image_format == "png":
            assert path.suffix == ".png" and np.array_equal(cv2.imread(str(path)), pixels)
        else:
            assert path.suffix == ".jpg"


def test_invalid_observation_format_is_rejected_before_access_or_output(tmp_path):
    from mmc_coin_battery_station.calibration.motion_observation import record

    directory = tmp_path / "invalid"
    with pytest.raises(ValueError, match="image format"):
        record(None, None, directory, image_format="unsupported")
    assert not directory.exists()


@pytest.mark.parametrize("bad_rms", [2.1, float("nan"), -1.0])
def test_contact_fit_cannot_replace_bad_final_frame_with_earlier_good_frame(tmp_path, bad_rms):
    import hashlib
    import json

    from mmc_coin_battery_station.calibration.contact_solution import solve

    camera = tmp_path / "camera.json"
    camera.write_text("{}")
    planes = tmp_path / "planes.json"
    planes.write_text(
        json.dumps(
            {
                "solution_sha256": hashlib.sha256(camera.read_bytes()).hexdigest(),
                "contacts": [
                    {
                        "run": "test",
                        "id": "contact",
                        "qualification": {"qualified": True, "compression_direction": 1},
                        "held_tail_sequences": [2, 3, 4],
                        "planes": [
                            {
                                "stage": "held",
                                "sequence": i,
                                "reprojection_rms_px": bad_rms if i == 4 else 0.1,
                            }
                            for i in range(1, 5)
                        ],
                    }
                ],
            }
        )
    )
    with pytest.raises(ValueError, match="three stable held planes"):
        solve(planes, camera, ["test:contact"])


def test_image_axis_constraint_rejects_another_camera_calibration(tmp_path):
    import hashlib
    import json

    from mmc_coin_battery_station.calibration.contact_solution import solve

    camera = tmp_path / "camera.json"
    camera.write_text("{}")
    planes = tmp_path / "planes.json"
    planes.write_text(
        json.dumps({"solution_sha256": hashlib.sha256(camera.read_bytes()).hexdigest()})
    )
    constraint = tmp_path / "constraint.json"
    constraint.write_text(json.dumps({"schema_version": 1, "camera_solution_sha256": "different"}))
    with pytest.raises(ValueError, match="axis constraint.*provenance"):
        solve(planes, camera, [], axis_plane_constraint_path=constraint)


def test_contact_exclusion_mask_scales_conservatively_and_rejects_bad_rectangle():
    from mmc_coin_battery_station.calibration.contact_planes import image_mask

    definition = {"image_size": [10, 10], "rectangles": [[1, 2, 3, 4]]}
    mask = image_mask(definition, [15, 15])
    assert mask.shape == (15, 15)
    assert (mask[3:6, 1:5] == 0).all()
    assert mask[2, 1] == 255 and mask[6, 1] == 255
    definition["rectangles"] = [[3, 2, 1, 4]]
    with pytest.raises(ValueError, match="rectangle"):
        image_mask(definition, [15, 15])


@pytest.mark.parametrize("contact_model", ["circular_lip", "point"])
def test_contact_fit_rejects_parallel_realistic_planes_without_installing_frame(
    tmp_path, contact_model
):
    import hashlib
    import json

    import numpy as np
    from mmc_coin_battery_station.calibration.contact_solution import solve

    camera = tmp_path / "camera.json"
    camera.write_text(
        json.dumps({"hand_eye": {"cam2end_matrix": np.eye(4).tolist()}, "frames": {}})
    )
    contacts = [
        {
            "run": "test",
            "id": str(i),
            "qualification": {"qualified": True, "compression_direction": 1},
            "tracking_geometry": {
                "image_size": [1280, 720],
                "moving_roi": [604, 491, 654, 525],
                "fixed_roi": [590, 625, 675, 710],
                "resampling": "linear",
            },
            "held_tail_sequences": [1, 2, 3],
            "planes": [
                {
                    "stage": "held",
                    "sequence": j,
                    "reprojection_rms_px": 0.1,
                    "normal_camera": [0, 0, -1],
                    "offset_m": -0.1,
                    "compression_px": 3.0,
                }
                for j in [1, 2, 3]
            ],
        }
        for i in range(8)
    ]
    planes = tmp_path / "planes.json"
    planes.write_text(
        json.dumps(
            {
                "solution_sha256": hashlib.sha256(camera.read_bytes()).hexdigest(),
                "contacts": contacts,
            }
        )
    )
    result = solve(planes, camera, [f"test:{i}" for i in range(8)], contact_model=contact_model)
    assert result["status"] == "rejected"
    assert "do not constrain" in result["reason"]
    assert result["accepted"] is False and result["controller_frame_installed"] is False
    assert result["contact_model"] == contact_model
    changed = json.loads(planes.read_text())
    changed["contacts"][-1]["tracking_geometry"]["resampling"] = "area"
    planes.write_text(json.dumps(changed))
    with pytest.raises(ValueError, match="tracking conventions differ"):
        solve(planes, camera, [f"test:{i}" for i in range(8)])


def test_corner_correction_preserves_command_orientation_and_checks_probe_endpoint():
    import numpy as np
    from mmc_coin_battery_station.calibration.corner_alignment import corner_corrected_pose

    p = contact_plan()
    p["contact"].update(approach_mode="tool_axis", stroke_m=0.008)
    p["corner_alignment"] = {"gain": 0.5, "step_limit_m": 0.00075, "total_limit_m": 0.006}
    origin = {"position": [0.3, 0, 0.05], "orientation": [1, 0, 0, 0]}
    command = copy.deepcopy(origin)
    command["position"][0] += 0.0004
    state = {"tcp_pose": origin, "target_tcp_pose": command}
    target = corner_corrected_pose(
        state, {"translation_camera_m": [0.002, 0, 0]}, np.eye(4), origin, p
    )
    assert target["position"] == pytest.approx([0.30115, 0, 0.05])
    assert target["orientation"] == command["orientation"]
    assert state["target_tcp_pose"]["position"][0] == 0.3004
    p["workspace_min"][2] = 0.045
    with pytest.raises(AcquisitionFault, match="probe leaves workspace"):
        corner_corrected_pose(state, {"translation_camera_m": [0, 0, 0]}, np.eye(4), origin, p)
    state["target_tcp_pose"]["position"][0] = 0.31
    with pytest.raises(AcquisitionFault, match="nearby commanded hold"):
        corner_corrected_pose(state, {"translation_camera_m": [0, 0, 0]}, np.eye(4), origin, p)


def test_corner_source_hash_and_frozen_target_are_checked_before_hardware(tmp_path):
    import hashlib

    import cv2
    import numpy as np
    from mmc_coin_battery_station.calibration.corner_alignment import load_corner_inputs

    p = contact_plan()
    p["sampling_mode"] = "corner_contact"
    p["contact"].update(approach_mode="tool_axis", stroke_m=0.008)
    for pose in [p["start"], p["waypoints"][0]["pose"]]:
        pose["orientation"] = [1, 0, 0, 0]

    def source(name, data):
        path = tmp_path / name
        path.write_text(json.dumps(data))
        return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}

    camera = source(
        "camera.json",
        {
            "frames": {},
            "pattern_sha256": "pattern",
            "wrist_intrinsics": {"image_size": [1280, 720]},
            "hand_eye": {"cam2end_matrix": np.eye(4).tolist()},
        },
    )
    candidate = source(
        "tip.json",
        {
            "frames": {},
            "camera_solution_sha256": camera["sha256"],
            "tracking_geometry": {
                **{k: p["contact"][k] for k in ("image_size", "moving_roi", "fixed_roi")},
                "resampling": "linear",
            },
            "spring_contact_model": {"tip_camera_m": [0, 0, 0.1], "contact_axis_camera": [0, 0, 1]},
        },
    )
    reference = source(
        "target.json",
        {
            "pattern_sha256": "pattern",
            "observation": {
                "point_ids": [15],
                "object_points_m": [[0, 0, 0], [0.02, 0, 0], [0.02, 0.02, 0], [0, 0.02, 0]],
            },
        },
    )
    mask = source("mask.json", {"image_size": [1280, 720], "rectangles": []})
    free = tmp_path / "free.png"
    assert cv2.imwrite(str(free), np.zeros((720, 1280, 3), np.uint8))
    p["corner_alignment"] = {
        "camera_solution": camera,
        "contact_solution": candidate,
        "target_reference": reference,
        "mask": mask,
        "free_reference": {
            "path": str(free),
            "sha256": hashlib.sha256(free.read_bytes()).hexdigest(),
        },
        "marker_id": 15,
        "corner_index": 2,
        "gain": 0.5,
        "step_limit_m": 0.00075,
        "total_limit_m": 0.006,
        "error_limit_m": 0.004,
        "tolerance_m": 0.0002,
        "minimum_gap_m": 0.0015,
        "maximum_gap_m": 0.007,
        "iterations": 12,
    }
    validate_plan(p)
    assert load_corner_inputs(p)[3] == pytest.approx([0.02, 0.02, 0])
    p["corner_alignment"]["marker_id"] = 99
    with pytest.raises(ValueError, match="corner identity"):
        validate_plan(p)
    p["corner_alignment"]["marker_id"] = 15
    (tmp_path / "tip.json").write_text("{}")
    with pytest.raises(ValueError, match="hash changed"):
        validate_plan(p)


@pytest.mark.parametrize(
    "error,expected_contact", [(0.0001, True), (0.0003, False), (0.005, False)]
)
def test_corner_contact_requires_two_converged_observations(monkeypatch, error, expected_contact):
    import numpy as np
    from mmc_coin_battery_station.calibration import corner_alignment as module
    from mmc_coin_battery_station.calibration.contact import ContactSampler

    sampler = object.__new__(module.CornerAlignmentSampler)
    pose = {"position": [0.3, 0, 0.05], "orientation": [1, 0, 0, 0]}
    sampler.plan = {
        "corner_alignment": {
            "iterations": 2,
            "marker_id": 15,
            "minimum_gap_m": 0.0015,
            "maximum_gap_m": 0.007,
            "error_limit_m": 0.004,
            "tolerance_m": 0.0002,
        }
    }
    sampler.camera = {
        "wrist_intrinsics": {
            "image_size": [1280, 720],
            "camera_matrix": [],
            "distortion_coefficients": [],
        },
        "hand_eye": {"cam2end_matrix": np.eye(4)},
    }
    sampler.candidate = {
        "spring_contact_model": {"tip_camera_m": [0, 0, 0.1], "contact_axis_camera": [0, 0, 1]}
    }
    sampler.mask, sampler.target, sampler.free_reference = None, [error, 0, 0], None
    sampler.report = {"samples": [], "corner_alignment": []}
    sampler.state = lambda: {"mode": "idle", "tcp_pose": pose}
    sampler.save = lambda: None
    sampler.snapshot = lambda *args: None
    sampler.monitored_move = lambda *args, **kwargs: {}
    sampler.await_alignment_hold = lambda *args: None
    calls = []
    monkeypatch.setattr(ContactSampler, "capture", lambda *args: calls.append("contact"))
    monkeypatch.setattr(module, "corner_corrected_pose", lambda *args: pose)
    monkeypatch.setattr(module, "filter_board_observation", lambda o, mask: o)
    board = np.eye(4)
    board[2, 3] = 0.105
    monkeypatch.setattr(
        module,
        "estimate_board_pose",
        lambda *args: {"board_to_camera": board, "reprojection_rms_px": 0.5},
    )

    def capture(self, entry, attempt):
        self.report["samples"].append(
            {
                "id": entry["id"],
                "after": {"tcp_pose": pose},
                "cameras": {
                    "wrist": {
                        "observation": {
                            "image_size": [1280, 720],
                            "count": 12,
                            "point_ids": [1, 2, 3],
                        }
                    }
                },
            }
        )

    monkeypatch.setattr(Sampler, "capture", capture)
    if expected_contact:
        sampler.capture({"id": "corner", "pose": pose})
        assert len(sampler.report["samples"]) == 2
        assert sampler.report["corner_alignment"][-1]["converged"]
        assert not sampler.report["corner_alignment"][-1]["target_directly_observed"]
    else:
        with pytest.raises(AcquisitionFault):
            sampler.capture({"id": "corner", "pose": pose})
    assert calls == (["contact"] if expected_contact else [])
    assert not sampler.alignment_active


def test_corner_alignment_aborts_on_new_spring_compression(monkeypatch):
    from mmc_coin_battery_station.calibration.contact import ContactSampler
    from mmc_coin_battery_station.calibration.corner_alignment import CornerAlignmentSampler

    sampler = object.__new__(CornerAlignmentSampler)
    sampler.alignment_active = True
    monkeypatch.setattr(
        ContactSampler, "snapshot", lambda *args: (None, {"spring": {"compression_px": 1.1}})
    )
    with pytest.raises(AcquisitionFault, match="not free"):
        sampler.snapshot("correction", object())
    # The normal contact phase retains its separate configured stopping threshold.
    sampler.alignment_active = False
    assert sampler.snapshot("descent", object())[1]["spring"]["compression_px"] == 1.1


def test_corner_waits_for_matching_hold_ack_but_rejects_replaced_motion(monkeypatch):
    from mmc_coin_battery_station.calibration import corner_alignment as module

    sampler = object.__new__(module.CornerAlignmentSampler)
    states = iter(
        [{"mode": "movel", "motion": {"id": "ours"}}, {"mode": "idle", "motion": {"id": "ours"}}]
    )
    sampler.state = lambda: next(states)
    sampler.confirm_owned_hold = lambda movement: "confirmed"
    monkeypatch.setattr(module.time, "sleep", lambda delay: None)
    assert sampler.await_alignment_hold({"command": {"id": "ours"}}) == "confirmed"
    sampler.state = lambda: {"mode": "idle", "motion": {"id": "other"}}
    with pytest.raises(AcquisitionFault, match="replaced"):
        sampler.await_alignment_hold({"command": {"id": "ours"}})
    sampler.state = lambda: {"mode": "movel", "motion": {"id": "ours"}}
    times = iter([0.0, 2.0])
    monkeypatch.setattr(module.time, "monotonic", lambda: next(times))
    with pytest.raises(AcquisitionFault, match="timed out"):
        sampler.await_alignment_hold({"command": {"id": "ours"}})


def test_corner_current_hold_observes_without_resending_a_position(monkeypatch):
    from mmc_coin_battery_station.calibration.contact import ContactSampler
    from mmc_coin_battery_station.calibration.corner_alignment import CornerAlignmentSampler

    sampler = object.__new__(CornerAlignmentSampler)
    pose = {"position": [0.3, 0, 0.05], "orientation": [1, 0, 0, 0]}
    sampler.plan = {"corner_alignment": {"align_current_hold": True}}
    sampler.report = {"moves": []}
    sampler.state = lambda: {"mode": "idle", "tcp_pose": pose}
    sampler.save = lambda: None
    calls = []
    monkeypatch.setattr(ContactSampler, "move", lambda *args: calls.append("move"))
    sampler.move(pose, "observe")
    assert calls == []
    assert not sampler.report["moves"][0]["hardware_command_sent"]
    changed = copy.deepcopy(pose)
    changed["position"][0] += 0.001
    with pytest.raises(AcquisitionFault, match="hold changed"):
        sampler.move(changed, "observe")
    assert len(sampler.report["moves"]) == 1


@pytest.mark.parametrize(
    "mode", ["visual_refinement", "contact_probe", "corner_contact", "marker_contact"]
)
def test_explicit_observation_envelope_cannot_change_contact_or_refinement_admission(mode):
    p = plan()
    p.update(
        sampling_mode=mode, stable_observation_envelope={"position_m": 0.006, "angle_rad": 0.03}
    )
    with pytest.raises(ValueError, match="measured-only"):
        validate_plan(p)


@pytest.mark.parametrize("value", [True, 0, -0.001, 0.0201, float("nan"), float("inf")])
def test_observation_envelope_is_finite_and_bounded(value):
    p = plan()
    p["stable_observation_envelope"] = {"position_m": value, "angle_rad": 0.03}
    with pytest.raises(ValueError, match="envelope"):
        validate_plan(p)


def test_observation_envelope_cannot_replace_required_goal_success():
    p = plan()
    p.update(
        require_goal_success=True,
        stable_observation_envelope={"position_m": 0.006, "angle_rad": 0.03},
    )
    with pytest.raises(ValueError, match="measured-only"):
        validate_plan(p)


@pytest.mark.parametrize("explicit", [False, True])
@pytest.mark.parametrize("offset,envelope", [(0.004, 0.006), (0.014, 0.02)])
def test_explicit_envelope_records_actual_stable_pose_without_goal_success(
    tmp_path, monkeypatch, explicit, offset, envelope
):
    from itertools import count

    from mmc_coin_battery_station.calibration import acquisition

    p = plan()
    if explicit:
        p["stable_observation_envelope"] = {"position_m": envelope, "angle_rad": 0.03}
    clock = count(0, 0.3)
    monkeypatch.setattr(acquisition.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(acquisition.time, "sleep", lambda _: None)
    measured = copy.deepcopy(p["start"])
    measured["position"][0] += offset

    class Robot:
        submitted = False
        polls = 0
        stops = 0

        def movel(self, *_a, **_kw):
            self.submitted = True
            return {"id": "ours", "duration": 0.1}

        def motion(self, _):
            self.polls += 1
            return {"status": "running" if self.polls < 8 else "aborted", "progress": 1}

        def stop(self):
            self.stops += 1

    robot = Robot()
    sampler = Sampler(robot, {}, None, p, tmp_path / "envelope")
    sampler.state = lambda: {
        "motion": {"id": "ours" if robot.submitted else "previous"},
        "tcp_pose": measured,
        "velocities": [0.0] * 6,
    }
    if explicit:
        result = sampler.move(p["start"], "sample")
        assert robot.stops == 1
        assert result["measured_pose"] == measured
        assert result["target_distance_m"] == pytest.approx(offset)
        assert "not target accuracy success" in result["result_scope"]
        assert result["observation_envelope"] == p["stable_observation_envelope"]
        assert not sampler.report["calibrated"]
    else:
        with pytest.raises(AcquisitionFault, match="movement ended"):
            sampler.move(p["start"], "sample")
        assert robot.stops == 0


@pytest.mark.parametrize(
    "position", [[0.401, 0, 0.05], [0.3, 0, 0.019], [0.3, 0], [float("nan"), 0, 0.05]]
)
def test_observation_envelope_never_allows_measured_workspace_escape(tmp_path, position):
    p = plan()
    p["stable_observation_envelope"] = {"position_m": 0.01, "angle_rad": 0.05}
    state = {
        "connected": True,
        "enabled": True,
        "command_ready": True,
        "errors": [],
        "feedback_age": 0.001,
        "mode": "idle",
        "frames": {},
        "tcp_pose": {"position": position, "orientation": [0, 0, 0, 1]},
        "control_lease": {"active": False},
        "gripper": {"connected": True, "width": 0.002},
    }
    robot = SimpleNamespace(state=lambda: state)
    sampler = Sampler(robot, {}, None, p, tmp_path / "workspace")
    with pytest.raises(AcquisitionFault, match="workspace"):
        sampler.state()


@pytest.mark.parametrize("change", ["implicit", "precision", "contact", "outside", "far", "angle"])
def test_predicted_observation_pose_remains_a_bounded_camera_only_plan(change):
    p = plan()
    p["stable_observation_envelope"] = {"position_m": 0.006, "angle_rad": 0.03}
    predicted = copy.deepcopy(p["start"])
    predicted["position"][0] += 0.03
    p["waypoints"][0]["predicted_observation_pose"] = predicted
    validate_plan(p)
    if change == "implicit":
        p.pop("stable_observation_envelope")
    elif change == "precision":
        p["require_goal_success"] = True
    elif change == "contact":
        p["sampling_mode"] = "marker_contact"
    elif change == "outside":
        predicted["position"][0] = 0.401
    elif change == "far":
        predicted["position"][0] = 0.351
    else:
        predicted["orientation"] = [0, 0, 0.1, 0.9949874371]
    with pytest.raises(ValueError):
        validate_plan(p)


@pytest.mark.parametrize("measurement_offset,expected_stop", [(0.004, True), (0.008, False)])
def test_prediction_selects_observation_region_without_changing_command_or_accuracy_result(
    tmp_path, monkeypatch, measurement_offset, expected_stop
):
    from itertools import count

    from mmc_coin_battery_station.calibration import acquisition

    p = plan()
    p["stable_observation_envelope"] = {"position_m": 0.006, "angle_rad": 0.03}
    predicted = copy.deepcopy(p["start"])
    predicted["position"][0] += 0.03
    p["waypoints"][0]["predicted_observation_pose"] = predicted
    measured = copy.deepcopy(predicted)
    measured["position"][0] += measurement_offset
    clock = count(0, 0.3)
    monkeypatch.setattr(acquisition.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(acquisition.time, "sleep", lambda _: None)

    class Robot:
        submitted = None
        polls = 0
        stops = 0

        def movel(self, pose, **_kw):
            self.submitted = copy.deepcopy(pose)
            return {"id": "ours", "duration": 0.1}

        def motion(self, _):
            self.polls += 1
            return {"status": "running" if self.polls < 8 else "aborted", "progress": 1}

        def stop(self):
            self.stops += 1

    robot = Robot()
    sampler = Sampler(robot, {}, None, p, tmp_path / "prediction")
    sampler.state = lambda: {
        "motion": {"id": "ours" if robot.submitted else "previous"},
        "tcp_pose": measured,
        "velocities": [0.0] * 6,
    }
    if expected_stop:
        result = sampler.move(p["start"], "p1")
        assert robot.stops == 1 and result["target"] == p["start"]
        assert result["predicted_observation_pose"] == predicted
        assert result["target_distance_m"] == pytest.approx(0.03 + measurement_offset)
        assert result["observation_distance_m"] == pytest.approx(measurement_offset)
        assert "not target accuracy success" in result["result_scope"]
        assert not sampler.report["calibrated"]
    else:
        with pytest.raises(AcquisitionFault, match="movement ended"):
            sampler.move(p["start"], "p1")
        assert robot.stops == 0
    assert robot.submitted == p["start"]


@pytest.mark.parametrize("value", [True, -1, 1.5, "1", None])
def test_hold_reference_revision_is_explicit_integer(value):
    p = plan()
    p["hold_reference_revision"] = value
    with pytest.raises(ValueError, match="hold_reference_revision"):
        validate_plan(p)


def test_execution_rejects_stale_reference_before_acquiring_control(tmp_path):
    p = plan()
    state = {
        "connected": True,
        "enabled": True,
        "command_ready": True,
        "errors": [],
        "feedback_age": 0.001,
        "mode": "idle",
        "frames": {},
        "tcp_pose": p["start"],
        "control_lease": {"active": False},
        "gripper": {"connected": True, "width": 0},
        "extra": {"hold_reference": {"revision": 2, "active": False}},
    }
    robot = SimpleNamespace(state=lambda: copy.deepcopy(state))
    sampler = Sampler(robot, {}, None, p, tmp_path / "reference")
    # Read-only observation can inspect a changed reference without acquiring it.
    assert sampler.state()["extra"]["hold_reference"]["revision"] == 2
    with pytest.raises(AcquisitionFault, match="hold reference"):
        sampler.run()
    sampler.plan["hold_reference_revision"] = 2
    assert sampler.state()["mode"] == "idle"
    state["extra"]["hold_reference"]["revision"] = 3
    with pytest.raises(AcquisitionFault, match="hold reference"):
        sampler.state()


def extended_plan():
    p = plan()
    p.update(
        require_goal_success=True,
        motor_velocity_limit_rad_s=0.15,
        goal_wait_timeout_s=905,
        extended_settling={"goal_settle_time_s": 360, "goal_timeout_s": 900},
    )
    return p


@pytest.mark.parametrize(
    "change",
    [
        {"extended_settling": None},
        {"extended_settling": {"goal_settle_time_s": True, "goal_timeout_s": 900}},
        {"extended_settling": {"goal_settle_time_s": 361, "goal_timeout_s": 900}},
        {"extended_settling": {"goal_settle_time_s": 360, "goal_timeout_s": 901}},
        {"extended_settling": {"goal_settle_time_s": 360, "goal_timeout_s": 359}},
        {"goal_wait_timeout_s": 900},
        {"goal_wait_timeout_s": 906},
        {"motor_velocity_limit_rad_s": 0.25},
        {"require_goal_success": False},
        {"sampling_mode": "marker_contact"},
    ],
)
def test_extended_settling_requires_exact_finite_monitored_declaration(change):
    p = extended_plan()
    assert validate_plan(p) == p
    p.update(change)
    with pytest.raises(ValueError, match="extended settling"):
        validate_plan(p)


@pytest.mark.parametrize("actual", [None, {}, {"motion.goal_settle_time": 0.2}])
def test_extended_settling_rejects_controller_mismatch_before_submission(tmp_path, actual):
    class Robot:
        def settings(self):
            return {"values": actual}

        def movel(self, *_args, **_kwargs):
            pytest.fail("mismatched controller must never receive a trajectory")

    sampler = Sampler(Robot(), {}, None, extended_plan(), tmp_path / "extended")
    with pytest.raises(AcquisitionFault, match="declared extended settling"):
        sampler.move(sampler.plan["start"], "test")
    assert sampler.report["moves"] == []


def test_declared_extended_wait_uses_live_settings_and_real_terminal(tmp_path, monkeypatch):
    from mmc_coin_battery_station.calibration import acquisition

    clock = [0.0]
    monkeypatch.setattr(acquisition.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(
        acquisition.time, "sleep", lambda seconds: clock.__setitem__(0, clock[0] + seconds)
    )
    p = extended_plan()

    class Robot:
        submitted = False

        def settings(self):
            return {
                "revision": 7,
                "values": {"motion.goal_settle_time": 360, "motion.goal_timeout": 900},
            }

        def movel(self, *_args, **_kwargs):
            self.submitted = True
            return {"id": "ours", "duration": 0.1}

        def motion(self, _):
            return {"status": "succeeded" if clock[0] >= 400 else "running", "progress": 1}

    robot = Robot()
    sampler = Sampler(robot, {}, None, p, tmp_path / "extended")
    sampler.state = lambda: {
        "mode": "movel",
        "motion": {"id": "ours" if robot.submitted else "previous"},
        "tcp_pose": p["start"],
        "velocities": [0] * 6,
    }
    assert sampler.move(p["start"], "goal")["status"] == "succeeded"
    assert 400 <= clock[0] < 401
    assert sampler.report["extended_settling_settings"]["revision"] == 7
