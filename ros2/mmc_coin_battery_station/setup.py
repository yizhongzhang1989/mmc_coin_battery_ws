from glob import glob

from setuptools import find_packages, setup

setup(
    name="mmc_coin_battery_station",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/mmc_coin_battery_station"]),
        ("share/mmc_coin_battery_station", ["package.xml"]),
        ("share/mmc_coin_battery_station/launch", glob("launch/*.launch.py")),
        ("share/mmc_coin_battery_station/config", glob("config/*.json")),
    ],
    package_data={"mmc_coin_battery_station": ["data/*.json"]},
    install_requires=["setuptools", "station_runtime==0.1.0"],
    extras_require={
        "calibration": ["industry-cv[calibration]>=0.2.0", "robot-application-toolkit>=0.1.0"],
    },
    python_requires=">=3.10",
    entry_points={
        "console_scripts": [
            "station-cli = mmc_coin_battery_station.cli:main",
            "station-node = mmc_coin_battery_station.node:main",
            "station-calibration-capture = mmc_coin_battery_station.calibration.acquisition:main",
            "station-calibration-solve = mmc_coin_battery_station.calibration.solve:main",
        ]
    },
    maintainer="MMC workstation contributors",
    maintainer_email="yizhongzhang1989@users.noreply.github.com",
    description="MMC coin battery station orchestration",
    license="Proprietary",
)
