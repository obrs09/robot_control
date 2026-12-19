from setuptools import setup
setup(name='lighting_aim_control',version='0.1.0',packages=['lighting_aim_control'],data_files=[('share/ament_index/resource_index/packages',['resource/lighting_aim_control']),('share/lighting_aim_control',['package.xml'])],install_requires=['setuptools'],zip_safe=True,entry_points={'console_scripts':["aim_controller = lighting_aim_control.aim_node:main"]})

