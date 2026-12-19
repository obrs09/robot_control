from setuptools import setup
setup(name='lighting_mast_manager',version='0.1.0',packages=['lighting_mast_manager'],data_files=[('share/ament_index/resource_index/packages',['resource/lighting_mast_manager']),('share/lighting_mast_manager',['package.xml'])],install_requires=['setuptools'],zip_safe=True,entry_points={'console_scripts':["mast_manager = lighting_mast_manager.manager_node:main","manual_joints = lighting_mast_manager.manual_cli:main"]})

