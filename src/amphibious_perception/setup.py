from setuptools import setup
setup(name='amphibious_perception',version='0.1.0',packages=['amphibious_perception'],data_files=[('share/ament_index/resource_index/packages',['resource/amphibious_perception']),('share/amphibious_perception',['package.xml'])],entry_points={'console_scripts':['line_follower=amphibious_perception.line_follower:main']})
