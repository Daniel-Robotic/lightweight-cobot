from setuptools import find_packages, setup

package_name = "iiwa_scene"

setup(
    name=package_name,
    version="2026.5.31",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="daniel",
    maintainer_email="grabardm@ml-dev.ru",
    description="Единый узел управления объектами сцены для симуляции и реального робота",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "iiwa_scene = iiwa_scene.node:main",
        ],
    },
)
