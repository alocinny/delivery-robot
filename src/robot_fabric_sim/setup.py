from glob import glob
from setuptools import find_packages, setup
from pathlib import Path
name = 'robot_fabric_sim'
assets = ['launch', 'config', 'platforms', 'urdf', 'rviz', 'worlds']
data = [('share/ament_index/resource_index/packages', ['resource/' + name]), ('share/' + name, ['package.xml'])]
for folder in assets:
    for path in Path(folder).rglob('*'):
        if path.is_file():
            data.append(('share/' + name + '/' + str(path.parent), [str(path)]))
setup(name=name, version='0.1.0', packages=find_packages(exclude=['test']),
      data_files=data, install_requires=['setuptools'], zip_safe=True,
      maintainer='Robot Fabric contributors', maintainer_email='maintainers@example.com',
      description='Reference simulation and ROS interface validation', license='Apache-2.0',
      entry_points={'console_scripts': ['check_bridge = robot_fabric_sim.check_bridge:main']})
