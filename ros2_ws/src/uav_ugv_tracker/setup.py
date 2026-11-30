from setuptools import setup

setup(
    name="uav_ugv_tracker",
    version="0.1.0",
    packages=["uav_ugv_tracker"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/uav_ugv_tracker"]),
        ("share/uav_ugv_tracker", ["package.xml"]),
        ("share/uav_ugv_tracker/launch", ["launch/tracker.launch.py"]),
        ("share/uav_ugv_tracker/models", ["models/ugv.sdf"]),
    ],
    maintainer="Muhammad Nabeel",
    maintainer_email="nabeel10561@gmail.com",
    description="UAV–UGV tracker for PX4 SITL.",
    license="Proprietary",
    entry_points={"console_scripts": ["tracker = uav_ugv_tracker.tracker:main", "rover = uav_ugv_tracker.rover:main"]},
)
