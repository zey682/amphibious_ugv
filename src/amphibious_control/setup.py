from setuptools import setup
setup(name='amphibious_control',version='0.1.0',packages=['amphibious_control'],data_files=[('share/ament_index/resource_index/packages',['resource/amphibious_control']),('share/amphibious_control',['package.xml'])],entry_points={'console_scripts':['control_manager=amphibious_control.control_manager:main']})
