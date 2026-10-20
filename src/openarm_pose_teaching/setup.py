from setuptools import find_packages, setup


package_name = "openarm_pose_teaching"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/pose_teaching.launch.py"]),
        ("share/" + package_name + "/config", ["config/teaching.yaml"]),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "pose_teaching_node = openarm_pose_teaching.pose_teaching_node:main",
        ],
    },
)
