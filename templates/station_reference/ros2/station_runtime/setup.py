from glob import glob

from setuptools import find_packages, setup

setup(
    name="station_runtime",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/station_runtime"]),
        ("share/station_runtime", ["package.xml"]),
        ("share/station_runtime/launch", glob("launch/*.launch.py")),
        ("share/station_runtime/config", glob("config/*.json")),
    ],
    package_data={"station_runtime": ["web/*.html", "web/*.js", "web/*.css", "data/*.xml"]},
    install_requires=["setuptools", "robot-runtime-common>=0.1.0", "robot-status-redis>=0.1.0"],
    extras_require={"cameras": ["industry-cv-ros>=0.1.0"]},
    python_requires=">=3.10",
    entry_points={},
    maintainer="MMC workstation contributors",
    maintainer_email="yizhongzhang1989@users.noreply.github.com",
    description="Reusable station reference runtime",
    license="Proprietary",
)
