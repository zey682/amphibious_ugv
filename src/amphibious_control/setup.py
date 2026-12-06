from glob import glob
from setuptools import setup

setup(
    name='amphibious_control',
    version='0.1.0',
    packages=['amphibious_control'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/amphibious_control']),
        ('share/amphibious_control', ['package.xml']),
        ('share/amphibious_control/launch', glob('launch/*.launch.py')),
    ],
    entry_points={
        'console_scripts': [
            'water_actuator=amphibious_control.water_actuator:main',
            'control_manager=amphibious_control.control_manager:main',
            'odom_estimator=amphibious_control.odom_estimator:main',
        ],
    },
)
