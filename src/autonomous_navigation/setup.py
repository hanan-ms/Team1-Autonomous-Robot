from glob import glob
from setuptools import find_packages, setup

package_name = 'autonomous_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s robot team',
    maintainer_email='team@example.invalid',
    description='Route planning, feedback control and task launch files.',
    license='All rights reserved',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'startup_gate = autonomous_navigation.startup_gate:main',
            'task2_controller = autonomous_navigation.map_route_controller:main',
            'task1_controller = autonomous_navigation.task1_controller:main',
          'motion_controller = autonomous_navigation.motion_controller_node:main',
        ],
    },
)
