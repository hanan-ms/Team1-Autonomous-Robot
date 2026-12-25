
from setuptools import find_packages, setup

package_name = 'autonomous_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['fastdds_large_data.xml']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s robot team',
    maintainer_email='team@example.invalid',
    description='Lane detection and ultrasonic obstacle sensing.',
    license='All rights reserved',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'task1_lane_detector = autonomous_perception.task1_lane_detector:main',
           'lane_detector = autonomous_perception.lane_detector_node:main',
	   'ultrasonic_adapter = autonomous_perception.ultrasonic_adapter_node:main',
       'obstacle_detector = autonomous_perception.obstacle_detector_node:main',
        ],
    },
)
