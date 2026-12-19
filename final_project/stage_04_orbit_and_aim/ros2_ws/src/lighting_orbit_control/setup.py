from setuptools import setup
setup(name='lighting_orbit_control', version='0.1.0', packages=['lighting_orbit_control'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/lighting_orbit_control']),
                  ('share/lighting_orbit_control', ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': ['orbit_controller = lighting_orbit_control.orbit_node:main',
                                       'orbit = lighting_orbit_control.cli:main']})
