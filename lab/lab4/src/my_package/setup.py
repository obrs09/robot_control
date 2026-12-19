import os
from glob import glob
from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_package'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),

    ('share/' + package_name, ['package.xml']),

    (os.path.join('share', package_name, 'launch'),
        glob('launch/*.launch.py')),

    (os.path.join('share', package_name, 'config'),
        glob('config/*.yaml')),
        ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': ['talker = my_package.talker:main',
        'listener = my_package.listener:main',
        'polygon = my_package.polygon:main',
        'odom_path = my_package.odom_path:main',
        'hexagon = my_package.hexagon:main',
        'dead_reckoning = my_package.dead_reckoning:main',
        'eight_trajectory = my_package.eight_trajectory:main',
        'obstacle_avoidance_light = my_package.obstacle_avoidance_light:main',
        'obstacle_avoidance = my_package.obstacle_avoidance:main',
        'vel_mux = my_package.vel_mux:main',
        ],
    },
)
