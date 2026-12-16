from setuptools import find_packages, setup

PACKAGE = "arm_driver"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
    ],
    install_requires=["setuptools"],   # robotic_arm comes from the pixi environment (software/pixi.toml)
    zip_safe=True,
    maintainer="hbenuid",
    maintainer_email="202489025+hbenuid@users.noreply.github.com",
    description="The arm's ROS nodes on robotic_arm: the mirror of the dashboard's live angles, the planning scene, "
                "the MuJoCo sim's window, the real arm's STOP window and its numbers, the fake CANable",
    license="none",
    entry_points={"console_scripts": [f"mirror = {PACKAGE}.mirror:main", f"scene = {PACKAGE}.scene:main",
                                    f"viewer = {PACKAGE}.viewer:main", f"stop_window = {PACKAGE}.stop:main",
                                    f"drive_fake = {PACKAGE}.fake_canable:main"]},
)
