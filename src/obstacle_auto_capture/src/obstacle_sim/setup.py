from glob import glob

from setuptools import find_packages, setup

package_name = "obstacle_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Akbar",
    maintainer_email="iqvipip123@gmail.com",
    description="Simulasi robot penghindar rintangan berkamera (Gazebo Harmonic + RViz2)",
    license="MIT",
    entry_points={
        "console_scripts": [
            "avoider_node = obstacle_sim.avoider_node:main",
            "field_markers = obstacle_sim.field_markers:main",
            "reset_robot = obstacle_sim.reset_robot:main",
            "gazebo_truth_tf = obstacle_sim.gazebo_truth_tf:main",
        ],
    },
)
