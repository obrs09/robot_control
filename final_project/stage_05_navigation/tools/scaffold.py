"""Generate package metadata and the stage-5 fixture from the existing model."""
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT/'ros2_ws/src'
packages = {
    'lighting_lidar': (['rclpy', 'sensor_msgs', 'tf2_ros'], ['scan_adapter = lighting_lidar.scan_node:main']),
    'lighting_obstacle_guard': (['rclpy', 'sensor_msgs', 'geometry_msgs', 'nav_msgs', 'std_msgs', 'std_srvs',
        'tf2_ros', 'visualization_msgs', 'python3-numpy', 'lighting_tag_perception', 'lighting_navigation_interfaces'],
        ['obstacle_guard = lighting_obstacle_guard.guard_node:main', 'navigation = lighting_obstacle_guard.cli:main']),
}
for name, (deps, entries) in packages.items():
    folder = SRC/name
    (folder/name).mkdir(parents=True, exist_ok=True)
    (folder/'resource').mkdir(exist_ok=True)
    (folder/name/'__init__.py').touch()
    (folder/'resource'/name).touch()
    (folder/'package.xml').write_text(f'''<?xml version="1.0"?>
<package format="3"><name>{name}</name><version>0.1.0</version>
<description>Stage 5A lidar and obstacle protection</description>
<maintainer email="student@example.invalid">Shuaizhou Wang</maintainer><license>Apache-2.0</license>
<buildtool_depend>ament_python</buildtool_depend>
{''.join('<exec_depend>'+d+'</exec_depend>' for d in deps)}
<export><build_type>ament_python</build_type></export></package>
''')
    (folder/'setup.cfg').write_text(f'[develop]\nscript_dir=$base/lib/{name}\n[install]\ninstall_scripts=$base/lib/{name}\n')
    extras = ", ('share/lighting_lidar/urdf', glob('urdf/*')), ('share/lighting_lidar/config', glob('config/*'))" if name == 'lighting_lidar' else ''
    (folder/'setup.py').write_text(f'''from setuptools import setup
from glob import glob
setup(name='{name}', version='0.1.0', packages=['{name}'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/{name}']),
                  ('share/{name}', ['package.xml']){extras}],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={{'console_scripts': {entries!r}}})
''')

share = SRC/'lighting_navigation_bringup'
for subdir in ('worlds', 'rviz'):
    (share/subdir).mkdir(parents=True, exist_ok=True)
tree = ET.parse(ROOT.parent/'stage_04_orbit_and_aim/ros2_ws/src/lighting_aim_bringup/worlds/stage4.sdf')
world = tree.getroot().find('world')
world.set('name', 'stage5')
for name, pose, size, color in [
    ('orbit_obstacle', '1.12 -0.72 0.325 0 0 0', '0.30 0.30 0.65', '0.95 0.35 0.08 1'),
    ('range_wall', '5 0 0.4 0 0 0', '0.1 4 0.8', '0.2 0.45 0.65 1')]:
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = pose
    link = ET.SubElement(model, 'link', name='body')
    for kind in ('collision', 'visual'):
        item = ET.SubElement(link, kind, name=kind)
        ET.SubElement(ET.SubElement(ET.SubElement(item, 'geometry'), 'box'), 'size').text = size
        if kind == 'visual':
            material = ET.SubElement(item, 'material')
            for tag in ('ambient', 'diffuse'):
                ET.SubElement(material, tag).text = color
ET.indent(tree)
tree.write(share/'worlds/stage5.sdf', encoding='unicode')
rviz = (ROOT.parent/'stage_04_orbit_and_aim/ros2_ws/src/lighting_orbit_bringup/rviz/orbit.rviz').read_text()
rviz = rviz.replace('  Tools:', '''    - Class: rviz_default_plugins/LaserScan
      Name: Lidar Scan
      Enabled: true
      Topic:
        Value: /scan
        Reliability Policy: Best Effort
        Durability Policy: Volatile
      Size (m): 0.035
      Style: Points
      Color Transformer: FlatColor
      Color: 255; 80; 50
    - Class: rviz_default_plugins/MarkerArray
      Name: Obstacle Protection
      Enabled: true
      Topic:
        Value: /navigation/markers
        Reliability Policy: Reliable
  Tools:''')
(share/'rviz/stage5.rviz').write_text(rviz)
