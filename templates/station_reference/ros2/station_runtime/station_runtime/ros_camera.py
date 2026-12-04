"""Retired acquisition entry; station launches industry_cv_ros camera nodes directly."""


def main():
    raise SystemExit(
        "Use ros2 launch mmc_coin_battery_station camera.launch.py id:=CAMERA_ID mode:=sim|hardware; "
        "the camera implementations are industry_cv_ros/camera_node_rtsp and camera_node_usb."
    )


if __name__ == "__main__":
    main()
