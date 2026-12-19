"""Blender: blender -b -P build_mount.py -- output_directory [preview_mesh.json]

X is across the two original silver chassis screws. Y points toward the bumper.
Z=0 is the surface around the two screws. All design coordinates are mm.
"""
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "support"))
import base_geometry as g

args = sys.argv[sys.argv.index("--")+1:] if "--" in sys.argv else []
OUT = Path(args[0]).resolve() if args else HERE
SCREW_PITCH = 60.0       # Approximate physical measurement. The tray takes up the error.
SHANK_BORE = 3.8
HEAD_POCKET = 8.0
TAB_FLOOR = 1.4
TRAY_BOTTOM = 41.0
TRAY_T = 5.0
CASE_GAP = 5.0
CENTER_Y = -29.0
ARM_OFFSET = 22.0
BOLT_ROWS = (-40.0, -16.0)
FAN_SIZE, FAN_THICKNESS = 30.0, 8.0
SHOE_X = 28.0


def slab(name, x0, y0, x1, y1, z0, z1, radius=1.2, group=None):
    return g.prism(name, g.rect(x0,y0,x1,y1,radius), z0,z1, group=group)


def make_foot(side, group, mat):
    # Local U grows outboard on each foot. The round OEM eye is independent of tray travel.
    anchor=side*SCREW_PITCH/2
    def x(u):
        return anchor+side*u
    def across(a,b):
        return sorted((x(a),x(b)))
    def shelf(name,u0,u1,y0,y1,z0,z1):
        left,right=across(u0,u1)
        return slab(name,left,y0,right,y1,z0,z1,0.8)
    left,right=across(-5.5,31.0)
    foot=slab("Left screw foot" if side<0 else "Right screw foot",
              left,-4.6,right,5.6,0,3.6,1.3,group)
    xz=[(x(u),z) for u,z in ((6.0,2.4),(30.5,2.4),(30.5,15),(23,15),(6.0,4.9))]
    g.join_solid(foot,g.prism("Anchor rib",xz,-3.3,4.2,"XZ"))
    web=[(4.7,2.7),(4.7,19),(-4.4,40.4),(-49.5,40.4),
         (-49.5,35.9),(-24,16),(-7,8),(-3,3.1)]
    lo,hi=across(26.0,31)
    g.join_solid(foot,g.prism("Rear-swept web",web,lo,hi,"YZ"))
    g.join_solid(foot,shelf("Slotted support ledge",17,31,-50,-4,36,TRAY_BOTTOM))
    g.join_solid(foot,shelf("Rear adjustable support lug",5,31,-24,-14,18,22))
    g.cut(foot,g.disc(x(0),0,SHANK_BORE),-1,5)
    g.cut(foot,g.disc(x(0),0,HEAD_POCKET),TAB_FLOOR,6)
    g.cut(foot,g.disc(x(10.5),-19,4.5),17,23)
    for y in BOLT_ROWS:
        g.cut(foot,g.slot(x(ARM_OFFSET),y,3.6,12,"Y"),35,TRAY_BOTTOM+1)
    return g.paint(foot,mat)


def make_tray(group, mat):
    outline=[(-50,-33),(50,-33),(50,-24),(64,-24),(64,22),(50,22),
             (50,33),(-50,33),(-50,22),(-64,22),(-64,-24),(-50,-24)]
    tray=g.prism("Rearward Pi shelf",g.rounded(outline,2.5),0,TRAY_T,group=group)
    g.cut(tray,g.disc(0,0,26),-1,TRAY_T+1)
    for sign in (-1,1):
        x=sign*SHOE_X
        g.cut(tray,g.rect(x-9,-23,x+9,23,1.4),-1,TRAY_T+1)
        for row in BOLT_ROWS:
            g.cut(tray,g.slot(sign*(SCREW_PITCH/2+ARM_OFFSET), row-CENTER_Y,3.6,12),-1,TRAY_T+1)
        for sy in (-1,1):
            a,b=sign*12.3,sy*12.3
            g.cut(tray,g.diagonal_slot(a,b,3.4,1.7,math.atan2(b,a)),-1,TRAY_T+1)
            x,y=sign*42.5,sy*26.5
            g.join_solid(tray,slab("Case seat",x-4.4,y-4.8,x+4.4,y+4.8,
                                   TRAY_T-.3,TRAY_T+CASE_GAP,1.6))
        g.cut(tray,g.slot(sign*12,-27,3,4),-1,TRAY_T+1)
    tray.location=(0,CENTER_Y,TRAY_BOTTOM)
    return g.paint(tray,mat)


def make_probe(group, mat):
    # Left eye is an exact copy of the original screw's contact area.
    # Right inspection slot gives a continuous visual test for 48–72 mm pitch.
    part=slab("Twin silver screw fit gauge",-5.5,-4.6,SCREW_PITCH+17,5.6,0,1.4,1.4,group)
    g.join_solid(part,slab("Round test seat",-5.5,-4.6,6.4,5.6,1.1,3.6,1.1))
    g.cut(part,g.disc(0,0,SHANK_BORE),-1,4)
    g.cut(part,g.disc(0,0,HEAD_POCKET),TAB_FLOOR,5)
    g.cut(part,g.slot(SCREW_PITCH,0,3.8,24),-1,3)
    # V-notch in the rear edge indicates the nominal 60 mm position.
    g.cut(part,[(SCREW_PITCH-1.2,-5),(SCREW_PITCH+1.2,-5),(SCREW_PITCH,-3.15)],-1,3)
    # Relieve the thin middle ribbon so it clears the central curve of the moulding.
    g.cut(part,g.rect(8,-6,43,1.0,1),-1,3)
    return g.paint(part,mat)


def hardware(group, mats):
    gray,black,pcb,blue,shell=mats
    def part(name,shape,low,high,material):
        return g.symbolic_part(name,shape,low,high,group,material)
    for s in (-1,1):
        x=s*SCREW_PITCH/2
        # The two anonymous screw heads mark the original screw seats in the photo.
        part("Original chassis screw head",g.disc(x,0,5.5),TAB_FLOOR,TAB_FLOOR+2,gray)
        stud=x+s*10.5
        part("Rear nylon support - illustrative setting",g.disc(stud,-19,4),8.5,28,gray)
        part("Nylon support head",g.disc(stud,-19,7.2),6,8.5,gray)
        for z in (15,22):
            part("Height lock nut",g.arc(stud,-19,3.9,0,360,6)[:-1],z,z+3,gray)
    low=TRAY_BOTTOM-FAN_THICKNESS
    h=FAN_SIZE/2
    fan=part("Fan frame 30 x 30 x 8",g.rect(-h,CENTER_Y-h,h,CENTER_Y+h,1),low,TRAY_BOTTOM,black)
    g.cut(fan,g.disc(0,CENTER_Y,26),low-1,TRAY_BOTTOM+1)
    for sx in (-1,1):
        for sy in (-1,1):
            g.cut(fan,g.disc(sx*12,CENTER_Y+sy*12,3),low-1,TRAY_BOTTOM+1)
    z=TRAY_BOTTOM+TRAY_T+CASE_GAP
    case=part("Lower clear shell footprint",g.rect(-46.3,CENTER_Y-31.7,46.3,CENTER_Y+31.7,2),z,z+2,shell)
    for x in (-23,23):
        g.cut(case,g.disc(x,CENTER_Y,6.3),z-1,z+3)
    for x in (-10,-5,0,5,10):
        g.cut(case,g.slot(x,CENTER_Y,2,14,"Y"),z-1,z+3)
    part("Raspberry Pi 4B outline",g.rect(-42.5,CENTER_Y-28,42.5,CENTER_Y+28,2),z+5,z+6.6,pcb)
    part("Pan tilt HAT outline",g.rect(-41,CENTER_Y-28,24,CENTER_Y+28,2),z+20,z+21.6,blue)
    part("Pan tilt schematic",g.rect(-19,CENTER_Y-7,1,CENTER_Y+8,1.4),z+21.6,z+40,black)
    part("Camera bracket schematic",g.rect(-23,CENTER_Y-5,5,CENTER_Y+7,1),z+40,z+43,black)
    cam=g.prism("Camera outline",g.rect(-21,z+42,3,z+63,1.3),CENTER_Y+2,CENTER_Y+3.6,"XZ",group)
    g.paint(cam,pcb)
    lens=g.prism("Front-facing camera lens",g.disc(-9,z+53,13),CENTER_Y+3.6,CENTER_Y+10,"XZ",group)
    g.paint(lens,black)


def save_preview_geometry(path,groups):
    bpy.context.view_layer.update()
    items=[]
    for group in groups:
        for obj in group.objects:
            obj.data.calc_loop_triangles()
            items.append(dict(name=obj.name,group=group.name,
                color=list(obj.data.materials[0].diffuse_color)[:3],
                vertices=[list(obj.matrix_world@v.co) for v in obj.data.vertices],
                triangles=[list(t.vertices) for t in obj.data.loop_triangles]))
    Path(path).write_text(json.dumps(items,separators=(",",":")),encoding="utf-8")


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.unit_settings.system="METRIC"
    scene.unit_settings.scale_length=.001
    scene.unit_settings.length_unit="MILLIMETERS"
    mount=g.collection("01 Printed mount")
    ref=g.collection("02 Hardware and electronics - illustrative")
    test=g.collection("03 Fit gauge - print first")
    teal=g.material("Deck",(.04,.36,.40))
    orange=g.material("Feet",(.85,.32,.075))
    gold=g.material("Sliding shoes",(.88,.60,.12))
    a,b=[make_foot(s,mount,orange) for s in (-1,1)]
    tray=make_tray(mount,teal)
    upp=g.make_shoe("Upper shoe",CASE_GAP,mount,gold)
    low=g.make_shoe("Lower clamp",3,mount,gold)
    gauge=make_probe(test,gold)
    parts={"tray":(tray,"flat"),"left_foot":(a,"left"),"right_foot":(b,"right"),
           "upper_shoe":(upp,"flat"),"lower_clamp":(low,"flat"),"fit_gauge":(gauge,"flat")}
    meshes={k:g.printable_mesh(*v) for k,v in parts.items()}
    (OUT/"STL").mkdir(parents=True,exist_ok=True)
    for name,mesh in meshes.items():
        g.write_stl(OUT/"STL"/(name+".stl"),mesh)
    g.write_plate(OUT/"01_fit_gauge.3mf",[("fit_gauge",meshes["fit_gauge"],0,0)])
    layout=[("tray",0,0),("left_foot",0,73),("right_foot",62,73),
            ("upper_shoe",0,122),("upper_shoe",30,122),("lower_clamp",60,122),("lower_clamp",90,122)]
    g.write_plate(OUT/"02_two_screw_mount.3mf",[(k,meshes[k],x,y) for k,x,y in layout])
    upp.rotation_euler.x=math.pi
    upp.location=(-SHOE_X,CENTER_Y,TRAY_BOTTOM+TRAY_T+CASE_GAP)
    low.location=(-SHOE_X,CENTER_Y,TRAY_BOTTOM-3)
    for obj in (upp,low):
        g.duplicate(obj,mount,obj.name+" B").location.x=SHOE_X
    hardware(ref,[g.material("Silver",(.54,.58,.59)),g.material("Fan",(.10,.13,.16)),
                  g.material("Pi green",(.12,.40,.23)),g.material("HAT blue",(.075,.18,.32)),
                  g.material("Case footprint",(.64,.77,.77))])
    test.hide_viewport=True
    test.hide_render=True
    for file in (Path(__file__),HERE/"support"/"base_geometry.py"):
        bpy.data.texts.load(str(file)).filepath=""
    for area in bpy.context.screen.areas:
        if area.type=="VIEW_3D":
            space=area.spaces.active
            space.overlay.show_overlays=False
            space.shading.color_type="MATERIAL"
            space.shading.show_cavity=True
            space.clip_end=5000
            space.region_3d.view_distance=245
            space.region_3d.view_location=(0,-22,39)
            space.region_3d.view_rotation=Vector((-.8,-1.3,-.75)).to_track_quat("-Z","Y")
            space.region_3d.view_perspective="ORTHO"
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/"Front_Pi_two_screws.blend"),compress=True)
    if len(args)>1:
        save_preview_geometry(args[1],[mount,ref])


if __name__=="__main__":
    main()
