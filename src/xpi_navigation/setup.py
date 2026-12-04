from setuptools import setup
import os
from glob import glob

package_name = 'xpi_navigation'

setup(
    name=package_name,
    version='0.5.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy'],
    zip_safe=True,
    maintainer='Viacheslav Karpizin',
    maintainer_email='viacheslav.karpizin@gmail.com',
    description='Indoor navigation and SLAM blocks for XPI',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'beacon_slam_node = xpi_navigation.beacon_slam_node:main',
            'diff_drive_odometry_node = xpi_navigation.diff_drive_odometry_node:main',
            'ble_ranging_node = xpi_navigation.ble_ranging_node:main',
            'ble_slam_node = xpi_navigation.ble_slam_node:main',
            'uwb_ranging_node = xpi_navigation.uwb_ranging_node:main',
            'optical_flow_node = xpi_navigation.optical_flow_node:main',
        ],
    },
)
