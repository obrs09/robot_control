from setuptools import setup
from glob import glob
setup(name='lighting_lidar', version='0.1.0', packages=['lighting_lidar'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/lighting_lidar']),
                  ('share/lighting_lidar', ['package.xml']), ('share/lighting_lidar/urdf', glob('urdf/*')), ('share/lighting_lidar/config', glob('config/*'))],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': ['scan_adapter = lighting_lidar.scan_node:main']})
