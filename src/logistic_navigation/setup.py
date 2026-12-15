from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'logistic_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Logistical Robot Team',
    maintainer_email='team@its.ac.id',
    description='Warehouse graph routing, mission manager, and launch files for Logistical Robot',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'route_planner = logistic_navigation.route_planner_node:main',
            'mission_manager = logistic_navigation.mission_manager_node:main',
        ],
    },
)
