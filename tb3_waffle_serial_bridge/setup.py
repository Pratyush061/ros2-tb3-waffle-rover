import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'tb3_waffle_serial_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.xml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pratyush-jain',
    maintainer_email='pjdev02@gmail.com',
    description='ROS 2 USB-Serial, Wi-Fi UDP bridge, and Lawnmower node for TB3 Waffle Vacuum',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'serial_bridge = tb3_waffle_serial_bridge.serial_bridge:main',
            'wifi_bridge = tb3_waffle_serial_bridge.wifi_bridge:main',
            'lawnmower = tb3_waffle_serial_bridge.lawnmower_node:main',
        ],
    },
)
