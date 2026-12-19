from setuptools import setup
setup(name='lighting_tag_perception', version='0.1.0', packages=['lighting_tag_perception'],
 data_files=[('share/ament_index/resource_index/packages',['resource/lighting_tag_perception']),('share/lighting_tag_perception',['package.xml'])],
 install_requires=['setuptools'], zip_safe=True,
 entry_points={'console_scripts':["apriltag_detector = lighting_tag_perception.detector_node:main","target_tracker = lighting_tag_perception.tracker_node:main"]})

