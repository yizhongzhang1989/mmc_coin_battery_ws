from mmc_coin_battery_station.configuration import workstation_config
from station_runtime.launching import description


def generate_launch_description():
    return description("robot_dashboard", workstation_config())
