from glob import glob

from setuptools import setup

package_name = "airsim_lio_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="moussaalkathemhammoud",
    description="Runs LIO-SAM on AirSim sensor data and streams its pose to slam_web.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lidar_converter = airsim_lio_bridge.lidar_converter:main",
            "imu_converter = airsim_lio_bridge.imu_converter:main",
            "slam_web_bridge = airsim_lio_bridge.slam_web_bridge:main",
        ],
    },
)
