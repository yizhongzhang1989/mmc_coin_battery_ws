"""A virtual camera exercises capture/replay through the browser and a native sim robot."""

import json
import subprocess
import threading
import time
from array import array
from pathlib import Path

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Joy
from station_runtime.devices import topic_endpoint
from station_runtime.ros_devices import DeviceAnnouncer
from std_msgs.msg import String


def exercise(page, node, config, tmp_path, client):
    station_id = config["station_id"]
    topic = "/" + station_id + "/virtual_board/image_raw"
    health_topic = "/" + station_id + "/virtual_board/health"
    publisher = node.create_publisher(Image, topic, qos_profile_sensor_data)
    health = node.create_publisher(String, health_topic, 1)
    announcement = DeviceAnnouncer(
        node,
        dict(
            station_id=station_id,
            id="virtual_board",
            kind="camera",
            mode="sim",
            topics={
                "image": topic_endpoint(topic, "sensor_msgs/msg/Image"),
                "health": topic_endpoint(health_topic, "std_msgs/msg/String", qos="reliable"),
            },
        ),
    )
    # Render a test-only 8 x 6 inner-corner board; the production detector remains the toolkit.
    raw = bytearray([230] * (640 * 480 * 3))
    for y in range(80, 360):
        for x in range(100, 460):
            value = 0 if ((x - 100) // 40 + (y - 80) // 40) % 2 == 0 else 255
            offset = (y * 640 + x) * 3
            raw[offset : offset + 3] = bytes([value] * 3)
    sequence = [0]
    publication_lock = threading.Lock()
    active = [True]

    def publish_frame():
        sequence[0] += 1
        image = Image()
        image.header.stamp = node.get_clock().now().to_msg()
        image.header.frame_id = "virtual_board_camera"
        image.height, image.width, image.encoding, image.step = 480, 640, "bgr8", 1920
        pixels = bytearray(raw)
        # Distinguish exposure records outside the board; repeated pose rejection is separate.
        pixels[:3] = bytes([sequence[0] % 256, (sequence[0] // 256) % 256, 200])
        # Typed ROS buffer avoids validating 921,600 Python integers on the Joy executor.
        image.data = array("B", pixels)
        publisher.publish(image)
        health.publish(
            String(data=json.dumps(dict(mode="sim", ready=True, received_unix=time.time())))
        )

    def publish():
        with publication_lock:
            if active[0]:
                publish_frame()

    timer = node.create_timer(0.1, publish)
    joy_topic = "/" + station_id + "/test_spacemouse"
    joy = node.create_publisher(Joy, joy_topic, qos_profile_sensor_data)
    command = {"axes": [0.0] * 6, "buttons": [0]}

    def publish_joy():
        with publication_lock:
            if active[0]:
                message = Joy(axes=command["axes"], buttons=command["buttons"])
                message.header.stamp = node.get_clock().now().to_msg()
                joy.publish(message)

    joy_timer = node.create_timer(0.03, publish_joy)
    try:
        page.click('[data-tab="session"]')
        page.wait_for_function(
            "[...document.getElementById('camera').options].some(o=>o.value==='virtual_board')"
        )
        page.select_option("#robot", "added_piper")
        page.select_option("#camera", "virtual_board")
        page.fill("#session-name", "ROS 虚拟板 + 原生机器人仿真")
        page.locator("details summary").filter(has_text="标定板参数").click()
        page.fill(
            "#pattern",
            json.dumps(
                {
                    "pattern_id": "standard_chessboard",
                    "parameters": {"width": 8, "height": 6, "square_size": 0.02},
                }
            ),
        )
        page.click("#create-session")
        page.wait_for_function(
            "document.getElementById('selected-session').textContent.includes('virtual_board')"
        )
        page.wait_for_function("document.getElementById('board-status').textContent.includes('48')")
        page.click('[data-tab="capture"]')
        page.click("#capture")
        page.wait_for_function("window.calibrationConsoleState?.samples===1")
        assert "拟合" in page.locator("#samples").inner_text()
        first_session = page.evaluate("window.calibrationConsoleState.session")
        page.screenshot(path=str(tmp_path / "console-captured.png"), full_page=True)
        # Startup remains disabled; enabling and replay require independent explicit UI actions.
        page.click('[data-tab="teaching"]')
        page.check("#interlock")
        page.click("#acquire")
        page.wait_for_function(
            "document.getElementById('control-status').textContent.includes('本页持有')"
        )
        page.click("#enable")
        page.wait_for_function(
            "document.getElementById('robot-status').textContent.includes('已使能')"
        )
        page.click("#freedrive-on")
        page.wait_for_function(
            "document.getElementById('robot-status').textContent.includes('freedrive')"
        )
        page.click("#freedrive-off")
        page.wait_for_function(
            "document.getElementById('robot-status').textContent.includes('idle')"
        )
        page.locator("#joints .joint").first.get_by_role("button", name="+", exact=True).click()
        deadline = time.monotonic() + 8
        while True:
            observed = client.query_state()
            if (observed.get("motion") or {}).get("status") == "succeeded":
                break
            assert time.monotonic() < deadline, observed.get("motion")
            time.sleep(0.04)
        page.click('[data-tab="capture"]')
        page.select_option("#split", "validation")
        page.click("#capture")
        page.wait_for_function("window.calibrationConsoleState.samples===2")
        # A ROS Joy source reaches the leased native controller only after the deadman release.
        page.click('[data-tab="teaching"]')
        page.fill("#joy-topic", joy_topic)
        page.click("#spacemouse")
        page.wait_for_function(
            "document.getElementById('spacemouse-status').textContent.includes('released')"
        )
        command.update(axes=[0.4, 0.0, 0.0, 0.0, 0.0, 0.0], buttons=[1])
        page.wait_for_function(
            "document.getElementById('robot-status').textContent.includes('servo_twist')"
        )
        command.update(axes=[0.0] * 6, buttons=[0])
        page.wait_for_function(
            "document.getElementById('spacemouse-status').textContent.includes('released')"
        )
        page.click("#stop")
        page.wait_for_function(
            "!document.getElementById('control-status').textContent.includes('本页持有')"
        )
        page.click("#acquire")
        page.wait_for_function(
            "document.getElementById('control-status').textContent.includes('本页持有')"
        )
        page.click('[data-tab="capture"]')
        for checkbox in page.locator("#samples input").all():
            checkbox.check()
        page.locator("details summary").filter(has_text="按记录位姿自动重采").click()
        page.fill("#workspace-min", "-.2,-.4,0")
        page.fill("#workspace-max", ".6,.4,.7")
        page.click("#preview-replay")
        page.wait_for_function(
            "document.getElementById('replay-preview').textContent.includes('waypoints')"
        )
        page.check("#setup-confirmed")
        page.click("#replay")
        page.wait_for_function(
            "document.getElementById('job').textContent.includes('replay · succeeded')",
            timeout=45000,
        )
        assert page.evaluate("window.calibrationConsoleState.session") != first_session
        assert page.evaluate("window.calibrationConsoleState.samples") == 2
        page.screenshot(path=str(tmp_path / "console-replayed.png"), full_page=True)
        # Cancelling another reviewed replay preserves the previous completed evidence.
        completed_session = page.evaluate("window.calibrationConsoleState.session")
        page.click('[data-tab="teaching"]')
        page.click("#acquire")
        page.wait_for_function(
            "document.getElementById('control-status').textContent.includes('本页持有')"
        )
        page.click('[data-tab="capture"]')
        page.click("#preview-replay")
        page.wait_for_function(
            "id=>document.getElementById('replay-preview').textContent.includes(id)",
            arg=completed_session,
        )
        page.check("#setup-confirmed")
        page.click("#replay")
        page.wait_for_function(
            "document.getElementById('job').textContent.includes('replay · running')"
        )
        page.click("#stop")
        page.wait_for_function(
            "document.getElementById('job').textContent.includes('replay · cancelled')"
        )
        evidence = page.evaluate("fetch('/api/calibration/state').then(r=>r.json())")
        assert any(e["kind"] == "replay_failed" for e in evidence["selected"]["events"])
        assert (
            next(s for s in evidence["sessions"] if s["id"] == completed_session)["sample_count"]
            == 2
        )
        page.screenshot(path=str(tmp_path / "console-replay-cancelled.png"), full_page=True)
        page.click('[data-tab="teaching"]')
        page.wait_for_function(
            "!document.getElementById('control-status').textContent.includes('本页持有')"
        )
        page.click("#acquire")
        page.wait_for_function(
            "document.getElementById('control-status').textContent.includes('本页持有')"
        )
        page.click("#disable")
        page.wait_for_function(
            "document.getElementById('robot-status').textContent.includes('未使能')"
        )
        page.click("#stop")
        # Solve through the actual UI using independently rendered optical views. These
        # fixtures test reports/coordinates; they are not claimed as live hardware captures.
        feedback_path = tmp_path / "report-fixture-feedback.json"
        feedback_path.write_text(json.dumps(client.query_state()))
        root = Path(__file__).parents[3]
        generated = subprocess.run(
            [
                str(root / ".venv-vision/bin/python"),
                str(Path(__file__).with_name("rendered_session.py")),
                "--config",
                str(tmp_path / "base.json"),
                "--feedback",
                str(feedback_path),
                "--output",
                str(tmp_path / "rendered-data"),
            ],
            capture_output=True,
            text=True,
            timeout=60,
        )
        assert generated.returncode == 0, generated.stdout + generated.stderr
        identity = json.loads(generated.stdout.strip().splitlines()[-1])["session"]
        page.click('[data-tab="session"]')
        page.wait_for_function(
            "id=>[...document.getElementById('sessions').options].some(o=>o.value===id)",
            arg=identity,
        )
        page.select_option("#sessions", identity)
        page.click("#select-session")
        page.wait_for_function("window.calibrationConsoleState.samples===36")
        page.click('[data-tab="capture"]')
        page.click("#solve")
        page.wait_for_function("Boolean(window.calibrationConsoleState.solution)", timeout=60000)
        page.wait_for_function(
            "window.calibrationSceneState?.frames.includes('camera/virtual_board') && window.calibrationSceneState?.frames.includes('board/rendered_board')"
        )
        page.click('[data-tab="results"]')
        assert page.locator("#reports a").count() == 2
        with page.expect_popup() as popup:
            page.locator("#reports a").first.click()
        report = popup.value
        report.wait_for_load_state("domcontentloaded")
        assert "calibration" in report.content().lower()
        report.wait_for_function(
            "document.querySelectorAll('img[src]').length>0 && [...document.querySelectorAll('img[src]')].filter(i=>i.getAttribute('src')).every(i=>i.complete&&i.naturalWidth>0)"
        )
        report.screenshot(path=str(tmp_path / "native-intrinsics-report.png"))
        report.close()
        page.screenshot(path=str(tmp_path / "console-calibrated.png"), full_page=True)
    except Exception as exc:
        (tmp_path / "console-workflow-error.txt").write_text(str(exc))
        page.screenshot(path=str(tmp_path / "console-workflow-failed.png"), full_page=True)
        raise AssertionError(
            page.locator("#notice").inner_text() + " / " + page.locator("#job").inner_text()
        )
    finally:
        announcement.close()
        with publication_lock:
            active[0] = False
            node.destroy_timer(timer)
            node.destroy_publisher(publisher)
            node.destroy_publisher(health)
            node.destroy_timer(joy_timer)
            node.destroy_publisher(joy)
