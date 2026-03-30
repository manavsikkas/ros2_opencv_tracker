import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ros2_opencv_tracker'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Manav Sikka',
    maintainer_email='manavsikkas@users.noreply.github.com',
    description='Real-time colour and object tracking using OpenCV and ROS2 with depth estimation',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'colour_tracker = ros2_opencv_tracker.colour_tracker:main',
            'pillar_counter = ros2_opencv_tracker.pillar_counter:main',
        ],
    },
)
