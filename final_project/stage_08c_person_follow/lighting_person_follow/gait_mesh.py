"""Partition the existing textured MakeHuman mesh at its hip bones for a slow articulated gait."""
from copy import deepcopy
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from lighting_person_detection.config import STAGE as DETECTION

SOURCE=DETECTION/'assets/gazebo/person_standing/meshes/standing.dae'
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}
PARTS=('body','left','right')


def walking_meshes(directory):
    original=ET.parse(SOURCE).getroot()
    rig=original.find(".//c:node[@id='v2']",NS)
    hips=rig.find("c:node[@id='hips']",NS)
    matrix=lambda n:np.fromstring(n.findtext('c:matrix',namespaces=NS),sep=' ').reshape(4,4)
    pivots=[(matrix(rig)@matrix(hips)@matrix(hips.find("c:node[@id='thigh_"+suffix+"']",NS)))[:3,3]
            for suffix in ('L','R')]
    pieces={part:deepcopy(original) for part in PARTS}
    for geometry in original.findall('c:library_geometries/c:geometry',NS):
        gid=geometry.get('id')
        mesh=geometry.find('c:mesh',NS)
        vertex_ref=mesh.find("c:vertices/c:input[@semantic='POSITION']",NS).get('source')[1:]
        positions=mesh.findtext(f"c:source[@id='{vertex_ref}']/c:float_array",namespaces=NS)
        points=np.fromstring(positions,sep=' ').reshape(-1,3)
        poly=mesh.find('c:polylist',NS)
        counts=np.fromstring(poly.findtext('c:vcount',namespaces=NS),dtype=int,sep=' ')
        if np.any(counts!=3): raise ValueError('Expected triangular source mesh')
        inputs=poly.findall('c:input',NS)
        stride=max(int(k.get('offset')) for k in inputs)+1
        v=next(int(k.get('offset')) for k in inputs if k.get('semantic')=='VERTEX')
        triangles=np.fromstring(poly.findtext('c:p',namespaces=NS),dtype=int,sep=' ').reshape(-1,3,stride)
        centroid=points[triangles[:,:,v]].mean(axis=1)
        # The lowered hands belong to the trunk. The denim and bare legs follow the hips.
        legs=(centroid[:,2]<min(p[2] for p in pivots)-.035)&(np.abs(centroid[:,0])<.255)
        groups=(~legs,legs&(centroid[:,0]>=0),legs&(centroid[:,0]<0))
        for (part,root),mask in zip(pieces.items(),groups):
            lib=root.find('c:library_geometries',NS)
            g=lib.find(f"c:geometry[@id='{gid}']",NS)
            if not np.any(mask):
                lib.remove(g)
                continue
            p=g.find('.//c:polylist',NS)
            n=int(mask.sum())
            p.set('count',str(n))
            p.find('c:vcount',NS).text=' '.join(['3']*n)
            p.find('c:p',NS).text=' '.join(map(str,triangles[mask].ravel()))
    ET.register_namespace('',NS['c'])
    for part,root in pieces.items():
        geometry_ids={g.get('id') for g in root.findall('c:library_geometries/c:geometry',NS)}
        scene=root.find('c:library_visual_scenes/c:visual_scene',NS)
        for node in list(scene):
            instance=node.find('c:instance_geometry',NS)
            if instance is None or instance.get('url')[1:] not in geometry_ids: scene.remove(node)
        for texture in root.findall('c:library_images/c:image/c:init_from',NS):
            texture.text=str((SOURCE.parent/texture.text).resolve())
        ET.ElementTree(root).write(Path(directory)/(part+'.dae'),encoding='utf-8',xml_declaration=True)
    return pivots
