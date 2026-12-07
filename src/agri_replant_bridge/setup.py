from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'agri_replant_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bb88',
    maintainer_email='1852616424@qq.com',
    description='Safe PX4 Offboard executor for E12 local ENU routes.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'offboard_tracker = agri_replant_bridge.offboard_tracker_node:main',
            'drop_simulator = agri_replant_bridge.drop_simulator_node:main',
        ],
    },
)
