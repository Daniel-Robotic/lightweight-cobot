from setuptools import find_packages, setup

package_name = "iiwa_visualization"

setup(
    name=package_name,
    version="2026.5.31",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/web",
            [
                "iiwa_visualization/web/index.html",
                "iiwa_visualization/web/app.js",
                "iiwa_visualization/web/style.css",
            ],
        ),
        (
            "share/" + package_name + "/web/vendor",
            [
                "iiwa_visualization/web/vendor/gzweb.bundle.js",
                "iiwa_visualization/web/vendor/VERSION.txt",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="daniel",
    maintainer_email="grabardm@ml-dev.ru",
    description=(
        "Интерактивная сцена Gazebo Harmonic в браузере: Gzweb SceneManager, "
        "локальные ресурсы и мост чтения WebSocket gz-launch"
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "iiwa_visualization_server = iiwa_visualization.server:main",
        ],
    },
)
