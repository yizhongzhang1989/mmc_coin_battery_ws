from ament_index_python.packages import get_package_share_directory
from station_runtime.launching import description


def generate_launch_description():
    share = get_package_share_directory("mmc_coin_battery_station")
    return description("dashboard", share + "/config/workstation.json")
