"""Build the Roomba 675 front Pi shelf. Coordinates and exports are millimetres.

blender -b --factory-startup --python-exit-code 1 -P build_front_pi.py -- OUTPUT
Bridge-top Z=0. Positive Y is toward the bumper on the photographed installation.
The front tie holes define X=+/-60, Y=0. The original bridge is fitted reversed.
"""
import importlib.util
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector

sys.dont_write_bytecode = True
SOURCE = Path(__file__).resolve()
OUT = Path(sys.argv[sys.argv.index("--") + 1]).resolve() if "--" in sys.argv else SOURCE.parent
LIBRARY = SOURCE.parent / "support" / "base_geometry.py"
if not LIBRARY.is_file():
    LIBRARY = SOURCE.parent.parent / "roomba675_actuator_base" / "build_base.py"
spec = importlib.util.spec_from_file_location("base_geometry", LIBRARY)
base = importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)

TIE_HALF_PITCH = 60.0
FRONT_LIP = 11.6
TRAY_BOTTOM = 28.0
TRAY_T = 5.0
CASE_STANDOFF = 5.0
CASE_LENGTH, CASE_WIDTH = 92.6, 63.4
CENTER_Y = 15.0
SHOE_X = 28.0
KEY_PITCH = 46.0  # Reference screw positions, each shoe permits independent adjustment.
FAN_PITCH = 24.6  # Rounded diagonal slots also accommodate 24 or 25 mm pitch.
FAN_SIZE, FAN_THICKNESS = 30.0, 8.0  # Approximate dimensions of the user's fan.
TRAY_OUTLINE = [(-49,-19),(49,-19),(49,4),(68,4),(68,44),(49,44),
                (49,49),(-49,49),(-49,44),(-68,44),(-68,4),(-49,4)]


def rect(x0, y0, x1, y1, trim=0):
    points = [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
    return base.rounded(points, trim, 5) if trim else points


def join_solid(obj, tool):
    mod = obj.modifiers.new("Join solid", "BOOLEAN")
    mod.operation, mod.solver, mod.object = "UNION", "EXACT", tool
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool, do_unlink=True)


def disc(x, y, diameter):
    return base.slot(x, y, diameter)


def diagonal_slot(x, y, d, travel, heading):
    c, s = math.cos(heading), math.sin(heading)
    return [(x+c*u-s*v, y+s*u+c*v) for u,v in base.slot(0,0,d,travel)]


def make_cheek(side, group, mat):
    # Constant X cross sections let each cheek print with its whole outer gusset flat.
    x = side*TIE_HALF_PITCH
    lo, hi = x-8, x+8
    foot = base.prism("Riser " + ("A" if side < 0 else "B"),
                      rect(lo,-8,hi,22,1.2),0,5.4,group=group)
    nose = base.prism("Front register",rect(lo,FRONT_LIP,hi,22,0.55),-3,1.0)
    join_solid(foot,nose)
    top = base.prism("Top ledge",rect(lo,5,hi,44,1.2),TRAY_BOTTOM-5,TRAY_BOTTOM)
    web_profile = [(-7,3),(5.6,TRAY_BOTTOM-1),(42.5,TRAY_BOTTOM-1),
                   (42.5,TRAY_BOTTOM-5),(21.0,4),(18.5,3)]
    # Only the outboard face carries a web. Leave both hole sets accessible inboard.
    wlo, whi = (lo,lo+3.5) if side < 0 else (hi-3.5,hi)
    web = base.prism("Outboard gusset",web_profile,wlo,whi,"YZ")
    join_solid(foot,web)
    join_solid(foot,top)
    base.cut(foot,disc(x,0,5.9),-1,7)
    # Open nose allows an existing tie loop to emerge ahead of the fixed black rail.
    return_slot=base.arc(0,0,3.0,180,360,24)
    return_slot=[(x+u,17.6+v) for u,v in return_slot]+[(x+3,24),(x-3,24)]
    base.cut(foot,return_slot,-4,7)
    for y in (14,34):
        base.cut(foot,disc(x,y,4.6),TRAY_BOTTOM-6,TRAY_BOTTOM+1)
    return base.paint(foot,mat)


def make_tray(group,mat):
    tray = base.prism("Ventilated tray",base.rounded(TRAY_OUTLINE,3.0),0,TRAY_T,group=group)
    for x in (-TIE_HALF_PITCH,TIE_HALF_PITCH):
        for y in (14,34):
            base.cut(tray,base.slot(x,y,4.6,8,"Y"),-1,TRAY_T+1)
    base.cut(tray,disc(0,CENTER_Y,26),-1,TRAY_T+1)
    for sx in (-1,1):
        # The window accepts the guide on the upper and lower clamping shoes.
        x = sx*SHOE_X
        base.cut(tray,rect(x-9,CENTER_Y-23,x+9,CENTER_Y+23,1.4),-1,TRAY_T+1)
        for sy in (-1,1):
            a,b = sx*FAN_PITCH/2,sy*FAN_PITCH/2
            base.cut(tray,diagonal_slot(a,CENTER_Y+b,3.4,1.7,math.atan2(b,a)),-1,TRAY_T+1)
            # Small feet support solid outer regions of the case at the height of the shoes.
            # Flat broad pads accommodate changes in clear-shell skirt and foot shapes.
            pad_x,pad_y = sx*42.5,CENTER_Y+sy*26.5
            pad=base.prism("Corner seat",rect(pad_x-4.4,pad_y-4.8,
                                              pad_x+4.4,pad_y+4.8,1.6),TRAY_T-.3,TRAY_T+CASE_STANDOFF)
            join_solid(tray,pad)
    # Separate small anchor for the fan lead on either side of the rear edge.
    for x in (-12,12):
        base.cut(tray,base.slot(x,-13,3.0,4),-1,TRAY_T+1)
    tray.location.z = TRAY_BOTTOM
    return base.paint(tray,mat)


def make_shoe(name,thickness,group,mat):
    # In print orientation, the broad bearing face rests on the bed, guide facing up.
    shoe=base.prism(name,rect(-12,-6,12,6,1.5),0,thickness,group=group)
    join_solid(shoe,base.prism("Guide",rect(-8.6,-5,8.6,5,1.25),thickness-.3,thickness+1))
    base.cut(shoe,base.slot(0,0,3.5,14),-1,thickness+2)
    return base.paint(shoe,mat)


def duplicate(obj,group,name):
    other=obj.copy()
    other.name=name
    group.objects.link(other)
    return other


def symbolic_part(name,profile,lo,hi,group,mat):
    obj=base.prism(name,profile,lo,hi,group=group)
    return base.paint(obj,mat)


def add_references(group):
    gray=base.material("Existing white printed bridge",(.67,.69,.70))
    case_mat=base.material("Housing envelope",(.32,.53,.61))
    fan_mat=base.material("Fan frame / reference",(.10,.13,.15))
    pcb_mat=base.material("Pi board / reference",(.03,.30,.13))
    blue=base.material("Pan-tilt HAT board / reference",(.035,.12,.29))
    # Original hole row at source Y41 now faces the bumper. No vehicle geometry
    # is inferred from the drawing. This model shows only the old bridge itself.
    plate=base.make_bridge(group,gray)
    plate.name="Existing white bridge | as fitted"
    plate.rotation_euler.z=math.pi
    plate.location=(0,41,-10)
    half_fan=FAN_SIZE/2
    fan_low=TRAY_BOTTOM-FAN_THICKNESS
    frame=symbolic_part("30 mm fan | check airflow on hardware",
                        rect(-half_fan,CENTER_Y-half_fan,half_fan,CENTER_Y+half_fan,1),
                        fan_low,TRAY_BOTTOM,group,fan_mat)
    base.cut(frame,disc(0,CENTER_Y,26),fan_low-1,TRAY_BOTTOM+1)
    for sx in (-1,1):
        for sy in (-1,1):
            base.cut(frame,disc(sx*12,CENTER_Y+sy*12,3),fan_low-1,TRAY_BOTTOM+1)
    shell_z=TRAY_BOTTOM+TRAY_T+CASE_STANDOFF
    case=symbolic_part("Clear case | footprint only",rect(-CASE_LENGTH/2,CENTER_Y-CASE_WIDTH/2,
                       CASE_LENGTH/2,CENTER_Y+CASE_WIDTH/2,3),shell_z,shell_z+2,group,case_mat)
    for x in (-KEY_PITCH/2,KEY_PITCH/2):
        base.cut(case,disc(x,CENTER_Y,6.4),shell_z-1,shell_z+3)
    for x in (-10,-5,0,5,10):
        base.cut(case,base.slot(x,CENTER_Y,2.2,15,"Y"),shell_z-1,shell_z+3)
    symbolic_part("Pi 4B | schematic",rect(-42.5,CENTER_Y-28,42.5,CENTER_Y+28,2),
                  shell_z+5,shell_z+6.5,group,pcb_mat)
    symbolic_part("Pan-Tilt HAT | schematic",rect(-41,CENTER_Y-28,-41+65,CENTER_Y+28,2),
                  shell_z+20,shell_z+21.6,group,blue)
    # Camera parts are visual landmarks only. No motion limits are inferred from this pose.
    pivot_x=-9
    symbolic_part("Pan servo | illustrative",rect(pivot_x-10,CENTER_Y-9,pivot_x+10,CENTER_Y+9,2),
                  shell_z+21.6,shell_z+39,group,fan_mat)
    symbolic_part("Tilt bracket | illustrative",rect(pivot_x-14,CENTER_Y-6,pivot_x+14,CENTER_Y+6,2),
                  shell_z+39,shell_z+43,group,fan_mat)
    camera=base.prism("Camera board | illustrative",rect(pivot_x-12,shell_z+42,pivot_x+12,shell_z+64,1.4),
                      CENTER_Y+3,CENTER_Y+4.6,"XZ",group)
    base.paint(camera,pcb_mat)
    lens=base.prism("Lens facing bumper | illustrative",disc(pivot_x,shell_z+54,13),
                    CENTER_Y+4.6,CENTER_Y+11,"XZ",group)
    base.paint(lens,fan_mat)


def printable_mesh(obj,orientation):
    bm=bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.dissolve_degenerate(bm,edges=list(bm.edges),dist=0.00004)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bmesh.ops.triangulate(bm,faces=list(bm.faces),ngon_method="BEAUTY")
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    if orientation=="flat":
        return base.mesh_on_bed(obj,"flat")
    # Right-hand rotations; the largest outside face is down on each riser.
    points=[]
    for v in obj.data.vertices:
        x,y,z=v.co
        points.append((y,z,x) if orientation=="left" else (y,-z,-x))
    low=[min(p[i] for p in points) for i in range(3)]
    points=[tuple(p[i]-low[i] for i in range(3)) for p in points]
    obj.data.calc_loop_triangles()
    return points,[tuple(t.vertices) for t in obj.data.loop_triangles]


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.unit_settings.system="METRIC"
    scene.unit_settings.scale_length=.001
    scene.unit_settings.length_unit="MILLIMETERS"
    parts=base.collection("01 | Printed parts in assembly position")
    refs=base.collection("02 | Hardware references - hide for bare mount")
    teal=base.material("Tray / petrol blue",(.035,.36,.42))
    amber=base.material("Risers / amber",(.82,.30,.06))
    gold=base.material("Sliding shoes / gold",(.94,.63,.12))
    tray=make_tray(parts,teal)
    a,b=[make_cheek(s,parts,amber) for s in (-1,1)]
    upper=make_shoe("Upper sliding shoe",CASE_STANDOFF,parts,gold)
    lower=make_shoe("Lower sliding washer",3,parts,gold)
    models={"tray":(tray,"flat"),"riser_A":(a,"left"),"riser_B":(b,"right"),
            "upper_shoe":(upper,"flat"),"lower_washer":(lower,"flat")}
    (OUT/"STL").mkdir(parents=True,exist_ok=True)
    meshes={k:printable_mesh(*pair) for k,pair in models.items()}
    for name,mesh in meshes.items():
        base.write_stl(OUT/"STL"/(name+".stl"),mesh)
    layout=[("tray",0,0),("riser_A",0,76),("riser_B",58,76),
            ("upper_shoe",0,114),("upper_shoe",30,114),("lower_washer",60,114),("lower_washer",90,114)]
    base.write_plate(OUT/"front_pi_mount.3mf",[(k,meshes[k],x,y) for k,x,y in layout])
    upper.rotation_euler.x=math.pi
    upper.location=(-SHOE_X,CENTER_Y,TRAY_BOTTOM+TRAY_T+CASE_STANDOFF)
    lower.location=(-SHOE_X,CENTER_Y,TRAY_BOTTOM-3)
    for obj,name in ((upper,"Upper sliding shoe B"),(lower,"Lower sliding washer B")):
        duplicate(obj,parts,name).location.x=SHOE_X
    add_references(refs)
    for file in (SOURCE,LIBRARY):
        script=bpy.data.texts.load(str(file))
        script.filepath=""
    for area in bpy.context.screen.areas:
        if area.type=="VIEW_3D":
            view=area.spaces.active
            view.overlay.show_overlays=False
            view.shading.color_type="MATERIAL"
            view.shading.show_cavity=True
            view.clip_end=5000
            view.region_3d.view_distance=270
            view.region_3d.view_location=(0,1,21)
            view.region_3d.view_rotation=Vector((-.9,-1.3,-.9)).to_track_quat("-Z","Y")
            view.region_3d.view_perspective="ORTHO"
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/"Roomba675_front_Pi.blend"),compress=True)


if __name__=="__main__":
    main()
