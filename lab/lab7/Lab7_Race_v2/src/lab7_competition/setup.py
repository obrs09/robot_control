from glob import glob
from setuptools import setup

name='lab7_competition'
setup(name=name,version='0.1.0',packages=[name],
      data_files=[
          ('share/ament_index/resource_index/packages',['resource/'+name]),
          ('share/'+name,['package.xml']),
          ('share/'+name+'/config',glob('config/*.yaml')),
          ('share/'+name+'/launch',glob('launch/*.launch.py'))],
      install_requires=['setuptools'],zip_safe=False,
      maintainer='Robotics Lab',maintainer_email='lab@example.invalid',
      description='Lab 7 autonomous vacuum collection',license='Unspecified',
      entry_points={'console_scripts':[
          'race = lab7_competition.mission_node:main',
          'receipt_camera = lab7_competition.receipt_camera:main',
          'table_vision = lab7_competition.stereo_node:main',
          'avoidance = lab7_competition.obstacle_avoidance_light:main',
          'drive_mux = lab7_competition.lab5_safe_mux:tag_turn_main',
          'arm_ready = lab7_competition.arm_ready:main']})
