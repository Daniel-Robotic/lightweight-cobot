from setuptools import find_packages, setup

package_name = 'iiwa_utils'

setup(
    name=package_name,
    version='2026.5.31',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='daniel',
    maintainer_email='grabardm@ml-dev.ru',
    description='cobot system utilities: configuration loading, URDF/XACRO processing, geometric data conversion',
    license='Apache-2.0',
)
