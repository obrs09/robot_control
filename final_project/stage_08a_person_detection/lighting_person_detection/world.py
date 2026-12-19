"""Reuse the surveyed room and replace its single tag and stand with the rotating person."""
import math
import tempfile
from xml.etree import ElementTree as ET
from pathlib import Path
from .config import ROOT, STAGE, EXPERIMENT


def participant_pose(xy=None):
    x, y = EXPERIMENT['center_xy'] if xy is None else xy
    return x, y, math.atan2(-y, -x)  # starts facing the robot's marked starting location


def create_world(xy=None, model=None, yaw=None):
    tree = ET.parse(ROOT/'stage_07b_memory_orbit/worlds/room.sdf')
    world = tree.getroot().find('world')
    world.remove(world.find("include[name='apriltag_target']"))
    world.remove(world.find("model[@name='tag_mount']"))
    if model is None:
        model = ET.parse(STAGE/'worlds/participant.sdf').getroot().find('model')
    x, y, facing_start = participant_pose(xy)
    yaw = facing_start if yaw is None else yaw
    pose = ET.Element('pose')
    pose.text = f'{x} {y} 0 0 0 {yaw}'
    model.insert(0, pose)
    world.append(model)
    with tempfile.NamedTemporaryFile(prefix='lighting_person_8a_', suffix='.sdf', delete=False) as f:
        tree.write(f, encoding='utf-8', xml_declaration=True)
    return Path(f.name)
