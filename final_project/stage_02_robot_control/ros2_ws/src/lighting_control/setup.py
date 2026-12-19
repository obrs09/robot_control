from glob import glob
from setuptools import setup
setup(name='lighting_control',version='0.1.0',packages=['lighting_control'],
      data_files=[('share/ament_index/resource_index/packages',['resource/lighting_control']),
                  ('share/lighting_control',['package.xml']),('share/lighting_control/config',glob('config/*.yaml'))],
      install_requires=['setuptools'],zip_safe=True,
      entry_points={'console_scripts':['command_guard = lighting_control.command_guard:main',
                                       'keyboard = lighting_control.keyboard:main',
                                       'joints = lighting_control.joint_command:main']})
