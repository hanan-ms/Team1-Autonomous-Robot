from setuptools import find_packages, setup

package_name = 'autonomous_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s robot team',
    maintainer_email='team@example.invalid',
    description='Markov localization using motion and sensor observations.',
    license='All rights reserved',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'task1_localizer = autonomous_localization.task1_localizer:main',
            'markov_localizer = autonomous_localization.markov_localizer:main'
        ],
    },
)
