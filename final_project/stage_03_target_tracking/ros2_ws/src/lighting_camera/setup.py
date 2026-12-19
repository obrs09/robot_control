from setuptools import setup
setup(name='lighting_camera', version='0.1.0', packages=['lighting_camera'],
 data_files=[('share/ament_index/resource_index/packages',['resource/lighting_camera']),('share/lighting_camera',['package.xml'])],
 install_requires=['setuptools'], zip_safe=True,
 entry_points={'console_scripts':["camera_parameters = lighting_camera.camera_node:main"]})

