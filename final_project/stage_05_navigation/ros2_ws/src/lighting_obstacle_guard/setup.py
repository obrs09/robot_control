from setuptools import setup
from glob import glob
setup(name='lighting_obstacle_guard', version='0.1.0', packages=['lighting_obstacle_guard'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/lighting_obstacle_guard']),
                  ('share/lighting_obstacle_guard', ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': ['obstacle_guard = lighting_obstacle_guard.guard_node:main', 'navigation = lighting_obstacle_guard.cli:main']})
