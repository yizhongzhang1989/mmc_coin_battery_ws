"""Select the site's canonical config; installed packages retain a portable default."""

import os
from pathlib import Path


def workstation_config():
    selected = os.getenv("MMC_STATION_CONFIG")
    if selected:
        return str(Path(selected).expanduser().resolve())
    from ament_index_python.packages import get_package_share_directory

    return str(
        (
            Path(get_package_share_directory("mmc_coin_battery_station"))
            / "config/workstation.json"
        ).resolve()
    )
