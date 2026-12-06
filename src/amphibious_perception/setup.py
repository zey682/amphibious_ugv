from glob import glob
from setuptools import setup

setup(
    name='amphibious_perception',
    version='0.1.0',
    packages=['amphibious_perception'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/amphibious_perception']),
        ('share/amphibious_perception', ['package.xml']),
        ('share/amphibious_perception/launch', glob('launch/*.launch.py')),
    ],
    entry_points={
        'console_scripts': [
            'line_follower=amphibious_perception.line_follower:main',
            'terrain_scan=amphibious_perception.terrain_scan:main',
            'cone_detector=amphibious_perception.cone_detector:main',
            'obstacle_detector=amphibious_perception.obstacle_detector:main',
            'perception_manager=amphibious_perception.perception_manager:main',
        ],
    },
)
