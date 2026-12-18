from setuptools import find_packages, setup

package_name = "iiwa_simulation"

setup(
    name=package_name,
    version="2026.5.31",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="daniel",
    maintainer_email="grabardm@ml-dev.ru",
    description="Управление миром Gazebo и согласование препятствий с MoveIt Planning Scene",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "iiwa_simulation = iiwa_simulation.node:main",
            "iiwa_cameras = iiwa_simulation.cameras_node:main",
        ],
    },
)
