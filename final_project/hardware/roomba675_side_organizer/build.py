"""Roomba side organizer. Blender -b --factory-startup -P build.py. Dimensions in mm."""
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "support"))
import base_geometry as g
import mast_base
import pi_mount

# Body datum: CLEAN centre, +Y toward the camera/bumper. Rail underside is Z=0.
RAIL_X = 113
CLAMP_ROWS = (-34, 16)
BOLT_SPREAD = 35
LOWER_Z = 22
DECK_T = 6
UPPER_GAPS = {-1: 100, 1: 65}  # Clear distance between lower top and upper underside.
POST_X = (77.5, 143.5)
POST_Y = (-62.4, 63.7)
SIDE_HOLES = (-34, 8)
SCREW_Y = 127


def slab(name, x0, y0, x1, y1, z0, z1, radius=1, group=None):
    return g.prism(name, g.rect(x0,y0,x1,y1,radius), z0,z1, group=group)


def drill(part, x, y, diameter, bottom, top):
    g.cut(part, g.disc(x,y,diameter), bottom, top)


def oblong(part, x, y, width, length, bottom, top, along="Y"):
    g.cut(part, g.slot(x,y,width,length-width,along), bottom,top)


def mirror(part):
    part.data.transform(Matrix.Diagonal((-1,1,1,1)))
    part.data.flip_normals()
    return part


def deck(group, upper=False):
    inner,outer = (61,151) if upper else (72,149)
    # Clip the outside corners to follow the circular chassis.
    outline = [(inner,-89),(outer-11,-89),(outer,-69),(outer,69),
               (outer-11,89),(inner,89)]
    part = g.prism("Deck",g.rounded(outline,2),0,DECK_T,group=group)
    if not upper:
        g.join_solid(part,slab("Accessory flange",62,-42,78,15,0,DECK_T,2))
        for y in SIDE_HOLES:
            drill(part,68,y,3.5,-1,7)
        for y in CLAMP_ROWS:
            for x in (RAIL_X-BOLT_SPREAD/2,RAIL_X+BOLT_SPREAD/2):
                drill(part,x,y,4.5,-1,8)
                drill(part,x,y,8.6,3,8)  # Flush ISO 7380 M4 button head.
    for x in POST_X:
        for y in POST_Y:
            drill(part,x,y,4.5,-1,7)
            if upper:
                drill(part,x,y,8.6,3,7)
    # Strap holes remain outside the pack footprints. Slot widths fit 15 mm webbing.
    lanes = (65.5,103,110,146.5) if upper else (78,142)
    for x in lanes:
        for y in ((-45,5,40) if upper else (-45,40)):
            oblong(part,x,y,4.1,18,-1,7)
    for sign in (-1,1):
        for x in ((76,95,117,133) if upper else (90,127)):
            cy=sign*85.25
            g.join_solid(part,slab("End pad",x-3.5,cy-1.75,x+3.5,cy+1.75,5.5,15,0.8))
    if upper:
        for x in (86,127):
            oblong(part,x,47.5,3.7,67,-1,7)
        for x in (87,127):
            oblong(part,x,-26,8,24,-1,7)
    else:
        # Short-edge tether, cable lash points and ventilation.
        oblong(part,81,75,4.1,14,-1,7,"X")
        for y in (-74,-19,1,55):
            oblong(part,78,y,3.2,7,-1,7)
        for x in (99,121):
            for y in (-58,-10,56):
                oblong(part,x,y,6,15,-1,7)
    return part


def spacer(group):
    p = slab("Upper saddle block", -24,-7,24,7,0,14,1.6,group)
    for x in (-17.5,17.5):
        drill(p,x,0,4.5,-1,15)
    return p


def keeper(group):
    p = slab("Under-rail jaw", -24,-7,24,7,0,5,1.6,group)
    for side in (-1,1):
        a,b=sorted((side*14,side*23))
        g.join_solid(p, slab("Rail side guide",a,-6,b,6,4.5,7,0.8))
        x=side*17.5
        drill(p,x,0,4.5,-1,8)
        # M4 standard nut, 7 mm across flats. Pocket opens underneath.
        radius=7.42/math.sqrt(3)
        poly=[(x+radius*math.cos(i*math.pi/3),radius*math.sin(i*math.pi/3)) for i in range(6)]
        g.cut(p,poly,-1,3.4)
    return p


def coupon(group):
    p=slab("Fit coupon top", -24,-8,24,8,0,6,2,group)
    for x in (-17.5,17.5):
        drill(p,x,0,4.5,-1,7)
        drill(p,x,0,8.6,3,7)
    return p


def stop(group):
    p=slab("Sliding end stop",-8,0,8,13,0,4,1.2,group)
    g.join_solid(p,slab("Contact lip",-8,0,8,2.7,3.5,13,0.9))
    for y in (5.5,10.5):
        drill(p,0,y,3.5,-1,5)
    return p


def service_plate(group):
    # The PCB and terminal panels are identical. Both accept cable ties.
    p=slab("Service panel",34,-51,74,25,0,4,2,group)
    for y in SIDE_HOLES:
        drill(p,68,y,3.5,-1,5)
    for x in (39.5,64.5):
        for y in (-39.5,13.5):
            # Four separate windows accommodate corner pitches ~50-56 x 22-28.
            g.cut(p,g.rect(x-3,y-3.4,x+3,y+3.4,.8),-1,5)
    for y in (-30,-15,0):
        for x in (39.5,60.5):
            oblong(p,x,y,3.4,8,-1,5)
    oblong(p,51,-13,8,38,-1,5)
    return p


def tether_foot(side,group,mat):
    foot=pi_mount.make_foot(side,group,mat)
    # Continue the outside web in its print plane, leaving the seating face intact.
    a,b=sorted((side*56,side*61))
    pts=[(-65,32),(-60,28),(-45,34.5),(-43,38),(-44,40),(-61,40),(-65,38)]
    g.join_solid(foot,g.prism("Tie ear",g.rounded(pts,1.1),a,b,"YZ"))
    g.cut(foot,g.slot(-57,35.3,3.3,7),a-1,b+1,"YZ")
    return foot


def copy_at(obj, name, group, pos):
    inst=obj.copy()
    inst.name=name
    group.objects.link(inst)
    inst.location=pos
    return inst


def reference(name,profile,z0,z1,mat):
    return g.paint(g.prism(name,profile,z0,z1,group=ref),mat)


bpy.ops.wm.read_factory_settings(use_empty=True)
scene=bpy.context.scene
scene.unit_settings.system="METRIC"
scene.unit_settings.length_unit="MILLIMETERS"
scene.unit_settings.scale_length=.001
prints=g.collection("01 | Printed organizer")
ref=g.collection("02 | Existing hardware and product envelopes")
test=g.collection("03 | Fit coupon only")
test.hide_viewport=True
test.hide_render=True
teal=g.material("Printed | petrol blue",(.06,.44,.48))
orange=g.material("Hardware | orange",(.93,.42,.10))
dark=g.material("Existing structure",(.14,.18,.19))
white=g.material("Existing bridge",(.76,.78,.76))
black=g.material("Anker",(.10,.13,.15))
gray=g.material("CUKTECH",(.46,.51,.54))
green=g.material("MD13S",(.13,.36,.26))
parts={}


def save_part(key,obj,orientation="flat",mat=teal):
    obj.name=key
    g.paint(obj,mat)
    mesh=g.printable_mesh(obj,orientation)
    g.write_stl(ROOT/"STL"/(key+".stl"),mesh)
    parts[key]=mesh
    return obj


(ROOT/"STL").mkdir(exist_ok=True)
sp=save_part("saddle",spacer(prints))
kp=save_part("jaw",keeper(prints))
st=save_part("end_stop",stop(prints),mat=orange)
fit=save_part("coupon",coupon(test))
for side,label in ((-1,"L"),(1,"R")):
    low=deck(prints)
    high=deck(prints,upper=True)
    panel=service_plate(prints)
    if side<0:
        for obj in (low,high,panel):
            mirror(obj)
    save_part("low_"+label,low).location.z=LOWER_Z
    upper_z=LOWER_Z+DECK_T+UPPER_GAPS[side]
    save_part("upper_"+label,high).location.z=upper_z
    save_part("panel_"+label,panel).location.z=LOWER_Z+DECK_T+8
    foot=save_part("front_foot_"+label,tether_foot(side,prints,teal),"left" if side<0 else "right")
    foot.location.y=SCREW_Y
    for y in CLAMP_ROWS:
        for master,z in ((sp,8),(kp,-5)):
            copy_at(master,master.name+" "+label+" "+str(y),prints,(side*RAIL_X,y,z))
    for x in POST_X:
        for y in POST_Y:
            reference("M4 metal standoff",g.disc(side*x,y,7.8),LOWER_Z+DECK_T,upper_z,orange)
    for x in (86,127):
        copy_at(st,"Sliding stop "+label,prints,(side*x,55 if side>0 else 46,upper_z+DECK_T))
    mast_base.make_rail(side,ref,dark)
    reference("Original silver screw",g.disc(side*30,SCREW_Y,5.5),1.4,3.4,gray)
for master in (sp,kp,st):
    bpy.data.objects.remove(master,do_unlink=True)

def pack(name,x,y,width,length,z,height,mat):
    return reference(name,g.rect(x-width/2,y-length/2,x+width/2,y+length/2,3),z,z+height,mat)

pack("Anker 347 | long edge down",-110.5,0,46.2,164.5,30,85.6,black)
pack("CUKTECH P23",110.5,0,55.1,159.9,30,55.1,gray)
pack("TalentCell YB12011000 | flat",106,-14,80,138,101,39,black)
pack("MD13S | insulating standoffs",52,-13,33,61,46,1.6,green)
reference("CLEAN",g.disc(0,0,48),-10,-6,white)
reference("Robot body | nominal",g.disc(0,0,340),-30,-10,dark)
mast_base.make_bridge(ref,white)
tray=pi_mount.make_tray(ref,gray)
tray.location.y+=SCREW_Y
pack("Actuator | simplified",-12,64,40,34,18,170,white)
pack("Front Pi housing",0,SCREW_Y-29,92.6,63.4,51,28,dark)

layouts={
    "00_fit": [("coupon",2,2),("jaw",2,23),("saddle",2,44)],
    "01_lower_L": [("low_L",2,2)], "02_lower_R":[("low_R",2,2)],
    "03_upper_L":[("upper_L",2,2)], "04_upper_R":[("upper_R",2,2)],
    "05_clamps_panels":[("panel_L",2,2),("panel_R",48,2)]+
        [(key,94+col*53,2+row*19) for col,key in enumerate(("jaw","saddle")) for row in range(3)]+
        [("end_stop",94+i*21,64) for i in range(4)],
    "06_front_feet":[("front_foot_L",2,2),("front_foot_R",82,2)]
}
for file,items in layouts.items():
    boxes=[]
    for key,x,y in items:
        vertices=parts[key][0]
        right=x+max(v[0] for v in vertices)
        back=y+max(v[1] for v in vertices)
        for ax,ay,bx,by in boxes:
            if x<bx+3 and ax<right+3 and y<by+3 and ay<back+3:
                raise ValueError(f"Insufficient space between parts on {file}")
        boxes.append((x,y,right,back))
    g.write_plate(ROOT/(file+".3mf"),[(k,parts[k],x,y) for k,x,y in items])
for area in bpy.context.screen.areas:
    if area.type=="VIEW_3D":
        space=area.spaces.active
        space.region_3d.view_rotation=Vector((-.47,.62,-.63)).to_track_quat("-Z","Y")
        space.region_3d.view_distance=470
        space.region_3d.view_location=(0,0,45)
        space.shading.color_type="MATERIAL"
        space.overlay.show_floor=False
bpy.ops.object.select_all(action="DESELECT")
bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(ROOT/"Side_organizer.blend"),compress=True)
