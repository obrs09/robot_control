"""Build genuinely different silhouettes and garment surfaces on the shared walking rig."""
import json
from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image, ImageOps
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from lighting_person_detection.config import STAGE as DETECTION
from lighting_person_follow.gait_mesh import NS, PARTS, SOURCE, walking_meshes
from lighting_person_follow.world import make_world

STAGE = Path(__file__).resolve().parents[1]
PEOPLE = json.loads((STAGE / 'config/people.json').read_text())
SHIRT = 'v2_tshirt02-mesh'
SHIRT_IMAGE = 'tshirt02_texture.png'
PANTS_IMAGE = 'jeans_basic_diffuse.png'


def deform(points, person, geometry=''):
    """Native mesh coordinates: lateral X, front/back Y, height Z in metres."""
    p = PEOPLE[person]
    out = np.array(points, dtype=float, copy=True)
    if person == 'reference':
        return out
    x, y, z = np.asarray(points).T
    waist = np.exp(-((z - 1.17) / .28)**2)
    out[:, 0] = x * p['width'] * (1 + p['waist'] * waist)
    out[:, 1] = y * p['depth'] * (1 + p['waist'] * waist)
    out[:, 2] = z * p['height']
    if geometry == SHIRT:
        # Offset the fabric around its cross-section; preserve the underlying body.
        radial = np.stack((x, y + .04), axis=1)
        radial /= np.maximum(.025, np.linalg.norm(radial, axis=1, keepdims=True))
        out[:, :2] += radial * p['shirt_loft_m']
        out[:, 2] -= p['hem_drop_m'] * np.clip((1.30 - z) / .30, 0, 1)
    return out


def positions(mesh):
    source = mesh.find("c:vertices/c:input[@semantic='POSITION']", NS).get('source')[1:]
    return mesh.find(f"c:source[@id='{source}']/c:float_array", NS)


def read_array(element):
    return np.fromstring(element.text, sep=' ').reshape(-1, 3)


def write_array(element, values):
    element.text = ' '.join('%.7g' % value for value in values.flat)


def reshape_mesh(geometry, person):
    mesh = geometry.find('c:mesh', NS)
    pos = positions(mesh)
    moved = deform(read_array(pos), person, geometry.get('id'))
    write_array(pos, moved)
    poly = mesh.find('c:polylist', NS)
    inputs = {i.get('semantic'): i for i in poly.findall('c:input', NS)}
    stride = 1 + max(int(i.get('offset')) for i in inputs.values())
    indices = np.fromstring(poly.findtext('c:p', namespaces=NS), dtype=int, sep=' ').reshape(-1, 3, stride)
    triangles = moved[indices[:, :, int(inputs['VERTEX'].get('offset'))]]
    normal_ids = indices[:, :, int(inputs['NORMAL'].get('offset'))]
    normal_source = inputs['NORMAL'].get('source')[1:]
    normals = mesh.find(f"c:source[@id='{normal_source}']/c:float_array", NS)
    old = read_array(normals)
    faces = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    faces[(faces * old[normal_ids].mean(axis=1)).sum(axis=1) < 0] *= -1
    accumulated = np.zeros_like(old)
    for column in normal_ids.T:
        np.add.at(accumulated, column, faces)
    lengths = np.linalg.norm(accumulated, axis=1)
    used = lengths > 1e-12
    old[used] = accumulated[used] / lengths[used, None]
    write_array(normals, old)


def color_garment(source, destination, rgb, striped):
    with Image.open(source) as original:
        cloth = original.convert('RGBA')
        light = ImageOps.autocontrast(cloth.convert('L'), cutoff=1)
        tones = .53 + .65 * np.asarray(light, dtype=np.float32) / 255.
        if striped:
            band = (np.arange(cloth.height) % 77 < 9)[:, None]
            tones = tones + .46 * band
        color = np.clip(tones[:, :, None] * np.asarray(rgb), 0, 255).astype(np.uint8)
        finished = Image.fromarray(color)
        finished.putalpha(cloth.getchannel('A'))
        finished.save(destination)


def participant_meshes(directory, person):
    hips = walking_meshes(directory)
    if person == 'reference':
        return hips
    p = PEOPLE[person]
    textures = SOURCE.parents[1] / 'materials/textures'
    replacements = {}
    for name, rgb in ((SHIRT_IMAGE, p['shirt_rgb']), (PANTS_IMAGE, p['pants_rgb'])):
        dest = directory / (person + '_' + name)
        color_garment(textures / name, dest, rgb, striped=person == 'tall' and name == SHIRT_IMAGE)
        replacements[name] = str(dest)
    for part in PARTS:
        path = directory / (part + '.dae')
        tree = ET.parse(path)
        for g in tree.findall('.//c:library_geometries/c:geometry', NS):
            reshape_mesh(g, person)
        for bitmap in tree.findall('.//c:library_images/c:image/c:init_from', NS):
            name = Path(bitmap.text).name
            if name in replacements:
                bitmap.text = replacements[name]
        tree.write(path, encoding='utf-8', xml_declaration=True)
    return deform(np.asarray(hips), person)


@lru_cache(maxsize=len(PEOPLE))
def standing_hull(person):
    """Independent scoring geometry. The estimator never imports this package."""
    tree = ET.parse(SOURCE)
    points = np.concatenate([deform(read_array(positions(g.find('c:mesh', NS))), person, g.get('id'))
                             for g in tree.findall('.//c:library_geometries/c:geometry', NS)])
    points = points[ConvexHull(points).vertices]
    pose = ET.parse(DETECTION / 'worlds/participant.sdf').findtext('.//visual/pose')
    pose = np.fromstring(pose, sep=' ')
    return Rotation.from_euler('xyz', pose[3:]).apply(points) + pose[:3]


def person_world(directory, person):
    if person == 'reference':
        return make_world(directory)
    p = PEOPLE[person]
    world = make_world(directory, lambda dest: participant_meshes(dest, person))
    tree = ET.parse(world)
    volume = tree.find(".//model[@name='participant']/link[@name='body']/collision")
    volume.find('pose').text = f"0 0 {.91 * p['height']} 0 0 0"
    volume.find('.//length').text = str(1.82 * p['height'])
    volume.find('.//radius').text = str(.21 * max(p['width'], p['depth']) + p['shirt_loft_m'])
    tree.write(world, encoding='utf-8', xml_declaration=True)
    return world
