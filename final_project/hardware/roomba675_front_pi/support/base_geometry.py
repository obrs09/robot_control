"""Blender source for the Roomba 675 fit prototype. All coordinates are in mm.

blender -b --factory-startup --python-exit-code 1 -P build_base.py -- OUTPUT_DIR
The four chassis locations on the RIGHT are reference positions from iRobot's
2018 Create 2 OI, p. 6. The left side is mirrored. Confirm on the actual 675.
"""
import math
import struct
import sys
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import bmesh
import bpy
from mathutils import Vector


OUTER_FRONT = (109.0, 88.0)
OUTER_REAR = (113.5, -78.0)
INNER_FRONT = (76.0, 50.46)
INNER_REAR = (51.82, -66.0)
CHASSIS_DIAM = 4.6
CHASSIS_SLOT_TRAVEL = 6.0
RAIL_T = 8.0
BRIDGE_T = 10.0
DECK = RAIL_T + BRIDGE_T
JOINT_X, JOINT_ROWS = 60.0, (41.0,89.0)
LUG_X, MAST_Y = -12.0, 64.0
EAR_T, PIN_Z = 10.0, 15.0
EAR_BOLT_X = 18.0
EAR_Y_MIN, EAR_Y_MAX, EAR_Y_NOM = 11.0, 18.0, 14.0
FACE_X, FACE_TRAVEL = 12.0, 6.0
BRACE_BOLT_X, BRACE_BOLT_Y = (24.0,40.0), 11.0
BAND_ROWS = (147.0,170.0)
PIN_BORES = {"6mm":6.7, "8mm":8.6}
HERE = Path(bpy.path.abspath("//")) if bpy.data.filepath else Path.cwd()
SCRIPT = Path(__file__) if "__file__" in globals() else None
OUT = Path(sys.argv[sys.argv.index("--")+1]) if "--" in sys.argv else (
    SCRIPT.parent if SCRIPT and SCRIPT.is_file() else HERE)


def rounded(points, setback, steps=7):
    """Trim polygon corners with short quadratic arcs, including re-entrant corners."""
    result = []
    for i, corner in enumerate(points):
        p = Vector(corner)
        a = Vector(points[i-1])-p
        b = Vector(points[(i+1)%len(points)])-p
        trim = min(setback,a.length*.38,b.length*.38)
        a = p + a.normalized()*trim
        b = p + b.normalized()*trim
        for j in range(steps+1):
            t = j/steps
            result.append(tuple((1-t)**2*a + 2*t*(1-t)*p + t*t*b))
    return result


def arc(x,y,r,a,b,n):
    return [(x+r*math.cos(math.radians(a+(b-a)*i/n)),
             y+r*math.sin(math.radians(a+(b-a)*i/n))) for i in range(n+1)]


def slot(x,y,d,travel=0,along="X"):
    r = d/2
    if travel == 0:
        points = arc(0,0,r,0,360,64)[:-1]
    else:
        points = arc(travel/2,0,r,-90,90,28)+arc(-travel/2,0,r,90,270,28)
    if along == "Y":
        points = [(-b,a) for a,b in points]
    return [(a+x,b+y) for a,b in points]


def collection(name):
    group = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(group)
    return group


def prism(name, outline, lo, hi, plane="XY", group=None):
    def vertex(a,b,t):
        return {"XY":(a,b,t),"XZ":(a,t,b),"YZ":(t,a,b)}[plane]
    verts = [vertex(a,b,t) for t in (lo,hi) for a,b in outline]
    n = len(outline)
    faces = [tuple(reversed(range(n))),tuple(range(n,2*n))]
    faces.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts,[],faces)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name,mesh)
    (group or bpy.context.scene.collection).objects.link(obj)
    return obj


def cut(obj,points,lo,hi,plane="XY"):
    tool = prism("cut",points,lo,hi,plane)
    mod = obj.modifiers.new("Machine opening","BOOLEAN")
    mod.operation,mod.solver,mod.object = "DIFFERENCE","EXACT",tool
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool,do_unlink=True)


def paint(obj,mat):
    obj.data.materials.clear()
    obj.data.materials.append(mat)
    for face in obj.data.polygons:
        face.material_index=0
    return obj


def material(name,rgb,metallic=0):
    m = bpy.data.materials.new(name)
    m.diffuse_color=(*rgb,1)
    m.use_nodes=True
    bs=m.node_tree.nodes.get("Principled BSDF")
    bs.inputs["Base Color"].default_value=(*rgb,1)
    bs.inputs["Metallic"].default_value=metallic
    bs.inputs["Roughness"].default_value=.38
    return m


def rail_outline():
    fx,fy=OUTER_FRONT
    rx,ry=OUTER_REAR
    ix,iy=INNER_REAR
    ifx,ify=INNER_FRONT
    return rounded([(JOINT_X-12,JOINT_ROWS[0]-11),(ifx+7,ify-20),
        (fx-8,ify-9),(rx-13,iy+17),(ix,iy+12),(ix-12,iy+10),
        (ix-12,iy-11),(rx+1,ry-12),(rx+13,ry-8),(fx+16,fy+7),
        (fx+9,fy+14),(JOINT_X-7,JOINT_ROWS[1]+13),(JOINT_X-12,JOINT_ROWS[1]+8)],4)


def make_rail(side,group,mat):
    name=("left" if side<0 else "right")+"_rail"
    outline=[(side*x,y) for x,y in rail_outline()]
    obj=prism(name,outline,0,RAIL_T,group=group)
    for x,y in (OUTER_FRONT,OUTER_REAR,INNER_FRONT,INNER_REAR):
        cut(obj,slot(x*side,y,CHASSIS_DIAM,CHASSIS_SLOT_TRAVEL),-1,RAIL_T+1)
    for y in JOINT_ROWS:
        cut(obj,slot(side*JOINT_X,y,5.6),-1,RAIL_T+1)
    return paint(obj,mat)


def bridge_outline():
    return rounded([(-70,30),(-46,30),(-35,33),(34,33),(45,30),
        (70,30),(72,38),(72,90),(71,98),(65,101),
        (-62,101),(-71,97),(-72,88),(-72,38)],4)


def make_bridge(group,mat):
    obj=prism("bridge",bridge_outline(),0,BRIDGE_T,group=group)
    # Scallops leave room for a 12 mm fender washer over either inner-front
    # chassis slot, even at the end of the slot. The brace fasteners sit inboard.
    for side in (-1,1):
        x,y=INNER_FRONT
        cut(obj,slot(side*x,y,14.4,CHASSIS_SLOT_TRAVEL),-1,BRIDGE_T+1)
    for x in (-JOINT_X,JOINT_X):
        for y in JOINT_ROWS:
            cut(obj,slot(x,y,5.6),-1,BRIDGE_T+1)
    def adjuster(x,y,travel,axis):
        # Recess the bottom button head and washer so they clear the two rails.
        cut(obj,slot(x,y,4.7,travel,axis),-1,BRIDGE_T+1)
        cut(obj,slot(x,y,10.4,travel,axis),-1,3.6)
    for x in (-EAR_BOLT_X,EAR_BOLT_X):
        for side in (-1,1):
            adjuster(LUG_X+x,MAST_Y+side*(EAR_Y_MIN+EAR_Y_MAX)/2,
                     EAR_Y_MAX-EAR_Y_MIN,"Y")
    # Each row has one continuous track for two bolts. Their fixed spacing
    # limits the whole brace to +/- FACE_TRAVEL without leaving a thin divider.
    x0,x1=BRACE_BOLT_X
    for y in (-BRACE_BOLT_Y,BRACE_BOLT_Y):
        adjuster(FACE_X+(x0+x1)/2,MAST_Y+y,x1-x0+2*FACE_TRAVEL,"X")
    obj.location.z=RAIL_T
    return paint(obj,mat)


def make_ear(key,group,mat):
    points=[(-25,0),(25,0),(25,6.7),(13,6.7),(8.3,PIN_Z)]
    points+=arc(0,PIN_Z,8.3,0,180,40)[1:]
    points+=[(-13,6.7),(-25,6.7)]
    obj=prism("ear_"+key,points,-EAR_T/2,EAR_T/2,"XZ",group)
    for x in (-EAR_BOLT_X,EAR_BOLT_X):
        cut(obj,slot(x,0,4.7),-1,8)
    cut(obj,slot(0,PIN_Z,PIN_BORES[key]),-7,7,"XZ")
    return paint(obj,mat)


def make_brace(group,mat):
    border=rounded([(8,0),(57,0),(57,9),(52,18),(23,104),(17,140),
                    (17,181),(0,181),(0,139),(8,119)],2.5)
    obj=prism("tower",border,-19,19,"XZ",group)
    access=rounded([(18.2,9),(47.2,9),(23,80),(17,102),(17,44)],2)
    cut(obj,access,-21,21,"XZ")
    for z in BAND_ROWS:
        cut(obj,slot(8.5,z,4.0,10,"Y"),-20,20,"XZ")
    for x in BRACE_BOLT_X:
        for y in (-BRACE_BOLT_Y,BRACE_BOLT_Y):
            cut(obj,slot(x,y,4.7),-1,10)
    obj.location=(FACE_X,MAST_Y,DECK)
    return paint(obj,mat)


def make_gauge(group):
    obj=prism("pin_gauge",rounded([(-20,-9),(20,-9),(20,9),(-20,9)],3),0,3,group=group)
    for x,d in zip((-9,9),PIN_BORES.values()):
        cut(obj,slot(x,0,d),-1,4)
    return obj


def mesh_on_bed(obj,orientation):
    obj.data.calc_loop_triangles()
    coords=[]
    for vertex in obj.data.vertices:
        x,y,z=vertex.co
        coords.append({"flat":(x,y,z),"side":(x,-z,y),"upside_down":(x,-y,-z)}[orientation])
    mins=[min(p[j] for p in coords) for j in range(3)]
    verts=[tuple(a-b for a,b in zip(p,mins)) for p in coords]
    faces=[tuple(t.vertices) for t in obj.data.loop_triangles]
    return verts,faces


def write_stl(path,mesh):
    verts,faces=mesh
    with path.open("wb") as f:
        f.write(b"Roomba 675 mast base - millimeters".ljust(80,b" ")+struct.pack("<I",len(faces)))
        for face in faces:
            a,b,c=[Vector(verts[i]) for i in face]
            normal=(b-a).cross(c-a).normalized()
            f.write(struct.pack("<12fH",*normal,*a,*b,*c,0))


def write_plate(path,items):
    model=ET.Element("model",{"xmlns":"http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
                              "unit":"millimeter","xml:lang":"en-US"})
    resources,build=ET.SubElement(model,"resources"),ET.SubElement(model,"build")
    for i,(name,mesh,dx,dy) in enumerate(items,1):
        points,faces=mesh
        obj=ET.SubElement(resources,"object",id=str(i),type="model",name=name)
        geom=ET.SubElement(obj,"mesh")
        vs,ts=ET.SubElement(geom,"vertices"),ET.SubElement(geom,"triangles")
        for p in points:
            ET.SubElement(vs,"vertex",dict(zip("xyz",[f"{v:.9g}" for v in p])))
        for a,b,c in faces:
            ET.SubElement(ts,"triangle",v1=str(a),v2=str(b),v3=str(c))
        ET.SubElement(build,"item",objectid=str(i),transform=f"1 0 0 0 1 0 0 0 1 {dx} {dy} 0")
    with zipfile.ZipFile(path,"w",zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml",'<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr("_rels/.rels",'<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="r0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr("3D/3dmodel.model",ET.tostring(model,encoding="utf-8",xml_declaration=True))


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.unit_settings.system="METRIC"
    scene.unit_settings.scale_length=.001
    scene.unit_settings.length_unit="MILLIMETERS"
    prints=collection("01 Mount | shown assembled")
    alt=collection("02 Alternate eyes | 6 mm pin")
    jigs=collection("03 Pin gauge")
    for sub in ("STL","3MF"):
        (OUT/sub).mkdir(parents=True,exist_ok=True)
    rail_mat=material("Rails / blue",(.067,.21,.32))
    bridge_mat=material("Bridge / turquoise",(.055,.36,.40))
    brace_mat=material("Brace / apricot",(.83,.275,.09))
    ear_mat=material("Clevis eyes / amber",(.94,.52,.14))
    left,right=[make_rail(s,prints,rail_mat) for s in (-1,1)]
    bridge=make_bridge(prints,bridge_mat)
    tower=make_brace(prints,brace_mat)
    gauge=make_gauge(jigs)
    parts={"left_rail":(left,"flat"),"right_rail":(right,"flat"),
           "bridge":(bridge,"upside_down"),"tower":(tower,"side"),"pin_gauge":(gauge,"flat")}
    for key,group in [("6mm",alt),("8mm",prints)]:
        obj=make_ear(key,group,ear_mat)
        obj.location=(LUG_X,MAST_Y-EAR_Y_NOM,DECK)
        second=obj.copy()
        group.objects.link(second)
        second.location.y=MAST_Y+EAR_Y_NOM
        parts["ear_"+key]=(obj,"side")
    meshes={name:mesh_on_bed(*data) for name,data in parts.items()}
    for name,mesh in meshes.items():
        write_stl(OUT/"STL"/(name+".stl"),mesh)
    layouts={"01_rails":[("left_rail",0,0),("right_rail",95,0)],
             "02_bridge":[("bridge",0,0)],"03_tower":[("tower",0,0)],
             "04_ears_6mm":[("ear_6mm",0,0),("ear_6mm",56,0)],
             "04_ears_8mm":[("ear_8mm",0,0),("ear_8mm",56,0)]}
    for name,items in layouts.items():
        write_plate(OUT/"3MF"/(name+".3mf"),[(k,meshes[k],x,y) for k,x,y in items])
    for group in (alt,jigs):
        group.hide_viewport=True
        group.hide_render=True
    if SCRIPT and SCRIPT.is_file():
        block=bpy.data.texts.load(str(SCRIPT))
        block.name="Rebuild base.py"
        block.filepath=""
    for area in bpy.context.screen.areas:
        if area.type=="VIEW_3D":
            space=area.spaces.active
            space.clip_end=6000
            space.region_3d.view_distance=485
            space.region_3d.view_location=(0,12,65)
            space.region_3d.view_rotation=Vector((-210,330,-200)).to_track_quat("-Z","Y")
            space.region_3d.view_perspective="ORTHO"
            space.overlay.show_overlays=False
            space.shading.color_type="MATERIAL"
            space.shading.show_cavity=True
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/"Roomba675_mast_base.blend"),compress=True)


if __name__=="__main__":
    main()
