"""Generate exact AprilTag bits as PNG and Gazebo geometry (no UV ambiguity)."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
SHARE = ROOT / 'ros2_ws/src/lighting_tracking_bringup'
cfg = yaml.safe_load((SHARE / 'config/stage3.yaml').read_text())
sys.path.insert(0, str(ROOT / 'ros2_ws/src/lighting_camera'))
from lighting_camera.model import intrinsics
camera = cfg['camera']
k = intrinsics(camera['width'], camera['height'], camera['horizontal_fov'])
calibration = {'camera_name': 'lighting_sim_camera', 'image_width': camera['width'],
               'image_height': camera['height'], 'distortion_model': 'plumb_bob',
               'camera_matrix': {'rows': 3, 'cols': 3, 'data': k.ravel().tolist()},
               'distortion_coefficients': {'rows': 1, 'cols': 5, 'data': [0.] * 5},
               'rectification_matrix': {'rows': 3, 'cols': 3, 'data': np.eye(3).ravel().tolist()},
               'projection_matrix': {'rows': 3, 'cols': 4, 'data': np.column_stack((k, np.zeros(3))).ravel().tolist()}}
(SHARE / 'config/camera_info_sim.yaml').write_text(
    '# Derived from the ideal simulator; not a measured hardware calibration.\n' + yaml.safe_dump(calibration, sort_keys=False))
size = float(cfg['tag']['size'])
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def material(visual, white):
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    mat = ET.SubElement(visual, 'material')
    ET.SubElement(mat, 'lighting').text = 'false'
    color = '1 1 1 1' if white else '0 0 0 1'
    ET.SubElement(mat, 'ambient').text = color
    ET.SubElement(mat, 'diffuse').text = color
    ET.SubElement(mat, 'emissive').text = color


def box(link, name, pose, dimensions, white):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = pose
    geometry = ET.SubElement(visual, 'geometry')
    ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = dimensions
    material(visual, white)


for tag_id in sorted({int(cfg['tag']['id']), 1}):
    folder = SHARE / f'models/apriltag_{tag_id}'
    folder.mkdir(parents=True, exist_ok=True)
    # 36h11: 6 data cells + 1 black border on each side = 8 x 8.
    bits = (cv2.aruco.generateImageMarker(dictionary, tag_id, 8)
            if hasattr(cv2.aruco, 'generateImageMarker') else cv2.aruco.drawMarker(dictionary, tag_id, 8))
    with_border = cv2.copyMakeBorder(bits, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(str(folder / f'tag36h11_{tag_id}.png'),
                cv2.resize(with_border, (800, 800), interpolation=cv2.INTER_NEAREST))
    sdf = ET.Element('sdf', version='1.8')
    model = ET.SubElement(sdf, 'model', name=f'apriltag_{tag_id}')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='board')
    cell = size / 8.
    board = 10 * cell
    # Model origin = center of the black tag's front plane. Face normal -X.
    # Image right = -Y, image down = -Z; white quiet margin is excluded from size.
    box(link, 'white_board', '0.012 0 0 0 0 0', f'0.02 {board} {board}', True)
    for row in range(8):
        for col in range(8):
            if bits[row, col] == 0:
                y, z = (3.5 - col) * cell, (3.5 - row) * cell
                box(link, f'cell_{row}_{col}', f'0.0015 {y} {z} 0 0 0',
                    f'0.003 {cell} {cell}', False)
    ET.indent(sdf)
    ET.ElementTree(sdf).write(folder / 'model.sdf', encoding='unicode')
    (folder / 'model.config').write_text(
        f'<model><name>AprilTag 36h11 ID {tag_id}</name><version>1.0</version>'
        '<sdf version="1.8">model.sdf</sdf><description>Procedural exact marker geometry.</description></model>')

# Same base environment, independent stage-3 fixture.
source = ROOT.parent / 'stage_02_robot_control/ros2_ws/src/lighting_sim/worlds/stage2.sdf'
world_tree = ET.parse(source)
world = world_tree.getroot().find('world')
world.set('name', 'stage3')
for model in list(world.findall('model')):
    if model.get('name') == 'reference_target':
        world.remove(model)
include = ET.SubElement(world, 'include')
ET.SubElement(include, 'uri').text = f"model://apriltag_{cfg['tag']['id']}"
ET.SubElement(include, 'name').text = 'apriltag_target'
ET.SubElement(include, 'pose').text = '3 0 1.0 0 0 0'
(SHARE / 'worlds').mkdir(exist_ok=True)
ET.indent(world_tree)
world_tree.write(SHARE / 'worlds/stage3.sdf', encoding='unicode')
print(f'Generated tag assets: family 36h11, black square {size} m, white board {size * 1.25} m')

