"""Closed-loop synthetic optics/contact fixture; never hardware or twin acceptance.

The fixture interpolates Cartesian commands and renders a planar board and a
spring patch. It has no IK, torque model, collision dynamics or ROS transport.
The real sampler, detector, PnP, correction, tracker, and cleanup run unpatched.
"""

import copy
import hashlib
import json
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from industry_cv import CameraCalibration
from mmc_coin_battery_station.calibration import acquisition, contact, corner_alignment
from mmc_coin_battery_station.calibration.acquisition import AcquisitionFault
from mmc_coin_battery_station.calibration.current_capture import BoardObserver, prepare_plan
from mmc_coin_battery_station.calibration.marker_target import analyze

TOOLKIT = (
    Path(__file__).resolve().parents[2]
    / "third_party/industry_cv/third_party/camera_calibration_toolkit"
)


class Clock:
    now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, duration):
        self.now += duration


class CartesianPlant:
    """Ideal Cartesian interpolation, explicit lease and externally stopped motion."""

    def __init__(self, clock, interrupt=False):
        self.clock, self.interrupt = clock, interrupt
        self.pose = {"position": [0.3015, 0, 0.105], "orientation": [1, 0, 0, 0]}
        self.target = copy.deepcopy(self.pose)
        self.commands, self.owner, self.active = [], None, None
        self.stops = 0
        self.external_stop = False

    def update(self):
        if self.active is None or self.active["status"] != "running":
            return
        command = self.active
        fraction = min(1.0, (self.clock.now - command["start"]) / command["duration"])
        self.pose["position"] = (
            (1 - fraction) * np.array(command["origin"]["position"])
            + fraction * np.array(command["target"]["position"])
        ).tolist()
        command["progress"] = fraction
        if (
            self.interrupt
            and command["target"]["position"][2] < command["origin"]["position"][2] - 0.007
            and fraction >= 0.15
        ):
            self.external_stop = True
            command["status"] = "cancelled"
            self.target = copy.deepcopy(self.pose)
        elif fraction == 1:
            command["status"] = "succeeded"

    def state(self):
        self.update()
        return copy.deepcopy(
            {
                "connected": True,
                "enabled": True,
                "command_ready": True,
                "errors": [],
                "feedback_age": 0,
                "frames": {},
                "mode": "movel" if self.active and self.active["status"] == "running" else "idle",
                "control_lease": {"active": self.owner is not None, "owner": self.owner},
                "gripper": {"connected": True, "width": 0},
                "tcp_pose": self.pose,
                "target_tcp_pose": self.target,
                "velocities": [0] * 6,
                "timestamp": self.clock.now,
                "motion": self.active,
            }
        )

    query_state = state

    def movel(self, pose, *, speed, angular_speed):
        assert self.owner and not self.external_stop
        self.update()
        duration = max(
            np.linalg.norm(np.array(pose["position"]) - self.pose["position"]) / speed, 0.02
        )
        self.active = {
            "id": str(len(self.commands) + 1),
            "duration": float(duration),
            "start": self.clock.now,
            "status": "running",
            "progress": 0,
            "origin": copy.deepcopy(self.pose),
            "target": copy.deepcopy(pose),
        }
        self.target = copy.deepcopy(pose)
        self.commands.append(self.active)
        return copy.deepcopy(self.active)

    def motion(self, identity):
        self.update()
        assert identity == self.active["id"]
        return copy.deepcopy(self.active)

    def stop(self):
        self.update()
        self.stops += 1
        if self.active and self.active["status"] == "running":
            self.active["status"] = "cancelled"
        self.target = copy.deepcopy(self.pose)

    def acquire_control(self, owner, duration):
        assert self.owner is None
        self.owner = owner

    def renew_control(self, duration):
        assert self.owner is not None

    def release_control(self):
        self.owner = None

    def settings(self):
        return {"scope": "synthetic Cartesian plant"}

    def fork(self, *, timeout):
        return nullcontext(self)


class Camera:
    def __init__(self, scene, role):
        self.scene, self.role, self.sequence = scene, role, 0

    def read(self, **kwargs):
        self.scene.clock.sleep(0.04)
        self.sequence += 1
        return SimpleNamespace(
            image=self.scene.render(self.role),
            sequence=self.sequence,
            connection_id="synthetic-" + self.role,
            received_monotonic=self.scene.clock.now,
            received_at_unix=1700000000 + self.scene.clock.now,
        )


class Scene:
    def __init__(self, clock, plant, calibration, loss):
        self.clock, self.plant, self.calibration, self.loss = clock, plant, calibration, loss
        self.texture = calibration.pattern.grid_board.generateImage((700, 450), marginSize=0)
        self.matrix = np.array([[600.0, 0, 640], [0, 600.0, 360], [0, 0, 1]])
        self.patch = np.random.default_rng(42).integers(20, 230, (30, 40, 3), dtype=np.uint8)

    def render(self, role):
        self.plant.update()
        image = np.full((720, 1280, 3), 255, np.uint8)
        if role == "overview":
            return image
        lost = self.loss == "initial" or (
            self.loss == "after_correction" and len(self.plant.commands) >= 2
        )
        before_probe = bool(getattr(self, "sampler", None) and self.sampler.report["contacts"])
        lost = lost or (self.loss == "before_probe" and before_probe)
        if role != "fixed" or not lost:
            position = self.plant.pose["position"] if role == "wrist" else [0.3, -0.0125, 0.15]
            translation = np.array([0.265 - position[0], position[1] - 0.01, position[2]])
            if self.loss == "board_shift_before_probe" and before_probe:
                translation[0] += 0.002
            corners = np.float32([[0, 0, 0], [0.07, 0, 0], [0.07, 0.045, 0], [0, 0.045, 0]])
            pixels = cv2.projectPoints(corners, np.zeros(3), translation, self.matrix, None)[
                0
            ].reshape(-1, 2)
            warp = cv2.getPerspectiveTransform(
                np.float32([[0, 0], [700, 0], [700, 450], [0, 450]]), pixels.astype(np.float32)
            )
            gray = cv2.warpPerspective(self.texture, warp, (1280, 720), borderValue=255)
            image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if role == "wrist":
            compression = max(0.0, 0.1 - self.plant.pose["position"][2]) * 2000
            offset = int(round(compression))
            image[100 + offset : 130 + offset, 100:140] = self.patch
            image[180:210, 100:140] = self.patch[::-1]
        return image


def make_simulation(tmp_path, monkeypatch, *, loss=None, interrupt=False):
    clock = Clock()
    for module in (acquisition, contact, corner_alignment):
        monkeypatch.setattr(module, "time", clock)
    pattern = {
        "pattern_id": "grid_board",
        "parameters": {"width": 3, "height": 2, "marker_size": 0.02, "marker_spacing": 0.005},
    }
    cal = CameraCalibration(TOOLKIT, pattern)
    plant = CartesianPlant(clock, interrupt)
    scene = Scene(clock, plant, cal, None)
    cameras = {role: Camera(scene, role) for role in ("wrist", "fixed", "overview")}

    def frozen(name, value):
        path = tmp_path / name
        path.write_text(json.dumps(value))
        return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}

    # The offline proposal format is exercised with synthetic fixtures only;
    # this test's declaration is not evidence that these frames are hardware.
    manifest = {"schema_version": 1, "mode": "hardware", "cameras": {}}
    for role in ("wrist", "fixed"):
        image = tmp_path / (role + ".png")
        assert cv2.imwrite(str(image), scene.render(role))
        manifest["cameras"][role] = {
            "image": image.name,
            "camera_ip": role,
            "image_size": [1280, 720],
            "sha256": hashlib.sha256(image.read_bytes()).hexdigest(),
            "received_at_unix": 1,
        }
    manifest_path = frozen("manifest.json", manifest)["path"]
    recipe = {
        "schema_version": 1,
        "task": "marker_center_touch",
        "station_id": "synthetic",
        "robot_id": "synthetic",
        "tool_id": "suction",
        "production_cameras": {"wrist": "wrist", "fixed": "fixed"},
        "target_camera": "fixed",
        "selection": "nearest_board_center_common_marker",
        "pattern": pattern,
    }
    reference = analyze(recipe, manifest_path, TOOLKIT, tmp_path / "target")
    assert reference["target"]["marker_id"] == 1
    camera = frozen(
        "camera.json",
        {
            "frames": {},
            "pattern_sha256": cal.pattern_sha256,
            "hand_eye": {"cam2end_matrix": np.eye(4).tolist()},
            "wrist_intrinsics": {
                "image_size": [1280, 720],
                "camera_matrix": scene.matrix.tolist(),
                "distortion_coefficients": [0] * 5,
            },
        },
    )
    probe = {
        "image_size": [1280, 720],
        "moving_roi": [100, 100, 140, 130],
        "fixed_roi": [100, 180, 140, 210],
        "stroke_m": 0.008,
        "speed_m_s": 0.001,
        "trigger_px": 2.5,
        "ceiling_px": 8,
        "approach_mode": "tool_axis",
    }
    candidate = frozen(
        "contact.json",
        {
            "frames": {},
            "camera_solution_sha256": camera["sha256"],
            "tracking_geometry": {
                **{k: probe[k] for k in ("image_size", "moving_roi", "fixed_roi")},
                "resampling": "linear",
            },
            "spring_contact_model": {"tip_camera_m": [0, 0, 0.1], "contact_axis_camera": [0, 0, 1]},
        },
    )
    start = copy.deepcopy(plant.pose)
    plan = {
        "schema_version": 1,
        "purpose": "camera_calibration",
        "sampling_mode": "marker_contact",
        "camera_mode": "sim",
        "robot_namespace": "/synthetic",
        "workspace_min": [0.2, -0.1, 0.08],
        "workspace_max": [0.4, 0.1, 0.12],
        "speed_m_s": 0.001,
        "angular_speed_rad_s": 0.03,
        "settle_s": 0.5,
        "start": start,
        "frames": {},
        "overview_device": "synthetic",
        "contact": probe,
        "waypoints": [{"id": "marker-1", "pose": start, "split": "validation"}],
        "corner_alignment": {
            "native_marker_id": 1,
            "camera_solution": camera,
            "contact_solution": candidate,
            "mask": frozen("mask.json", {"image_size": [1280, 720], "rectangles": []}),
            "target_reference": frozen("reference.json", reference),
            "free_reference": {
                "path": str(tmp_path / "wrist.png"),
                "sha256": manifest["cameras"]["wrist"]["sha256"],
            },
            "gain": 0.5,
            "step_limit_m": 0.00075,
            "total_limit_m": 0.006,
            "error_limit_m": 0.004,
            "tolerance_m": 0.0002,
            "minimum_gap_m": 0.0015,
            "maximum_gap_m": 0.007,
            "iterations": 12,
        },
    }
    sampler = corner_alignment.CornerAlignmentSampler(
        plant,
        {k: cameras[k] for k in ("wrist", "fixed")},
        BoardObserver(cal),
        prepare_plan(plan),
        tmp_path / "run",
        overview=cameras["overview"],
    )
    sampler.report["evidence_mode"] = "synthetic_optics_and_cartesian_contact_fixture"
    scene.loss = loss
    scene.sampler = sampler
    return sampler, plant


def test_rendered_marker_alignment_contact_and_exit(tmp_path, monkeypatch):
    sampler, plant = make_simulation(tmp_path, monkeypatch)
    sampler.run()
    assert sampler.report["status"] == "captured"
    assert plant.owner is None and plant.stops >= 2
    assert len(plant.commands) >= 4  # Approach, corrections, probe and retraction.
    assert sampler.report["corner_alignment"][-1]["converged"]
    assert len(sampler.report["marker_descent_checks"]) == 1
    result = sampler.report["contacts"][0]
    assert result["phase"] == "complete" and result["contact_observed"]
    assert result["visual_stop"] and result["qualification"]["qualified"]
    descent = next(
        command
        for command in plant.commands
        if command["target"]["position"][2] < command["origin"]["position"][2] - 0.007
    )
    np.testing.assert_allclose(plant.pose["position"], descent["origin"]["position"], atol=1e-12)
    assert abs(plant.pose["position"][0] - 0.3) < 0.0003
    assert not sampler.report["physical_marker_centering_verified"]
    assert not sampler.report["controller_frame_installed"]


@pytest.mark.parametrize("loss", ["initial", "after_correction"])
def test_lost_target_stops_without_probe_or_retry(tmp_path, monkeypatch, loss):
    sampler, plant = make_simulation(tmp_path, monkeypatch, loss=loss)
    with pytest.raises(AcquisitionFault, match="selected marker"):
        sampler.run()
    assert sampler.report["status"] == "stopped" and plant.owner is None
    assert not sampler.report["contacts"]
    assert len(plant.commands) == (0 if loss == "initial" else 2)
    assert not any(row.get("descent") for row in sampler.report["moves"])


def test_external_probe_stop_never_causes_automatic_retraction(tmp_path, monkeypatch):
    sampler, plant = make_simulation(tmp_path, monkeypatch, interrupt=True)
    with pytest.raises(AcquisitionFault, match="interrupted"):
        sampler.run()
    assert plant.external_stop and plant.owner is None
    assert sampler.report["status"] == "stopped"
    assert sampler.report["contacts"][0]["phase"] == "descent"
    assert sampler.report["moves"][-1]["descent"]
    assert not sampler.report["contacts"][0]["returned"]


@pytest.mark.parametrize("loss", ["before_probe", "board_shift_before_probe"])
def test_target_is_rechecked_after_free_spring_observation(tmp_path, monkeypatch, loss):
    sampler, plant = make_simulation(tmp_path, monkeypatch, loss=loss)
    with pytest.raises(AcquisitionFault, match="selected marker|alignment changed before descent"):
        sampler.run()
    assert sampler.report["status"] == "stopped" and plant.owner is None
    assert sampler.report["corner_alignment"][-1]["converged"]
    assert not any(row.get("descent") for row in sampler.report["moves"])
    assert not sampler.report["contacts"][0]["visual_stop"]
