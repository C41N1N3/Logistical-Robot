from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'logistic_control'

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
    description='OpenCV + PID line follower and prismatic lift controller for Logistical Robot',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'line_follower = logistic_control.line_follower_node:main',
            'lift_controller = logistic_control.lift_controller_node:main',
            'mock_camera = logistic_control.mock_camera_node:main',
        ],
    },
)
