"""A separately commanded walking fixture in the surveyed room; the robot cannot read its path."""
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from lighting_person_detection.config import STAGE as DETECTION
from lighting_person_detection.world import create_world
from .gait_mesh import walking_meshes

START_XY=(2.46,0.)


def field(parent,tag,value,**attrs):
    element=ET.SubElement(parent,tag,attrs)
    element.text=str(value)
    return element


def joint(model,name,kind,parent,child,axis,pivot=None):
    j=ET.SubElement(model,'joint',name=name,type=kind)
    field(j,'parent',parent); field(j,'child',child)
    if pivot is not None: field(j,'pose',' '.join(f'{v:.9f}' for v in pivot)+' 0 0 0',relative_to='body')
    a=ET.SubElement(j,'axis'); field(a,'xyz',axis)
    limit=ET.SubElement(a,'limit')
    for k,v in [('lower',-10),('upper',10),('effort',4000),('velocity',3)]: field(limit,k,v)


def controller(model,name,position=False):
    kind='JointPositionController' if position else 'JointController'
    file='joint-position-controller' if position else 'joint-controller'
    plugin=ET.SubElement(model,'plugin',name='ignition::gazebo::systems::'+kind,
                         filename=f'ignition-gazebo-{file}-system')
    field(plugin,'joint_name',name)
    field(plugin,'topic','/person_fixture/'+name)
    if position: field(plugin,'use_velocity_commands','true')


def make_world(directory,mesh_builder=walking_meshes):
    model=ET.parse(DETECTION/'worlds/participant.sdf').getroot().find('model')
    pivots=mesh_builder(directory)
    body=model.find("link[@name='body']")
    visual=body.find('visual')
    orientation=np.fromstring(visual.findtext('pose'),sep=' ')
    transform=Rotation.from_euler('xyz',orientation[3:])
    visual.find('.//uri').text=str(directory/'body.dae')
    for name in ('x_carriage','y_carriage'):
        link=ET.SubElement(model,'link',name=name)
        field(link,'gravity','false')
    joint(model,'walk_x','prismatic','anchor','x_carriage','1 0 0')
    joint(model,'walk_y','prismatic','x_carriage','y_carriage','0 1 0')
    model.find("joint[@name='body_turn']/parent").text='y_carriage'
    for name in ('walk_x','walk_y'): controller(model,name)
    for side,p in zip(('left','right'),pivots):
        link=ET.SubElement(model,'link',name=side+'_leg')
        field(link,'gravity','false')
        v=ET.SubElement(link,'visual',name=side+'_leg_skin')
        field(v,'pose',visual.findtext('pose'))
        mesh=ET.SubElement(ET.SubElement(v,'geometry'),'mesh')
        field(mesh,'uri',directory/(side+'.dae'))
        joint(model,side+'_hip','revolute','body',side+'_leg','0 1 0',orientation[:3]+transform.apply(p))
        controller(model,side+'_hip',position=True)
    return create_world(START_XY,model=model,yaw=0.)
