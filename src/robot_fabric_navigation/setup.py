from glob import glob
from setuptools import find_packages, setup
from pathlib import Path
name = 'robot_fabric_navigation'
assets = ['launch', 'config', 'platforms', 'urdf', 'rviz']
data = [('share/ament_index/resource_index/packages', ['resource/' + name]), ('share/' + name, ['package.xml'])]
for folder in assets:
    for path in Path(folder).rglob('*'):
        if path.is_file():
            data.append(('share/' + name + '/' + str(path.parent), [str(path)]))
setup(name=name, version='0.1.0', packages=find_packages(exclude=['test']),
      data_files=data, install_requires=['setuptools'], zip_safe=True,
      maintainer='Robot Fabric contributors', maintainer_email='maintainers@example.com',
      description='SLAM and Nav2 configuration', license='Apache-2.0',
      entry_points={'console_scripts': [
          'motion_gate = robot_fabric_navigation.motion:main',
          'frontier_explorer = robot_fabric_navigation.exploration:main',
      ]})
