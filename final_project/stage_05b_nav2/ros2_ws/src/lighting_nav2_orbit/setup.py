from setuptools import setup
setup(name='lighting_nav2_orbit', version='0.1.0', packages=['lighting_nav2_orbit'], data_files=[('share/ament_index/resource_index/packages', ['resource/lighting_nav2_orbit']), ('share/lighting_nav2_orbit', ['package.xml'])], install_requires=['setuptools'], zip_safe=True, entry_points={'console_scripts': ['nav2_orbit = lighting_nav2_orbit.coordinator:main']})
