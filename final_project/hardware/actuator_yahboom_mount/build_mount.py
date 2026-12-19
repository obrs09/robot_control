"""Rebuild the two printable parts in Blender. Coordinates and exports use mm.

Run Blender in the background with --python-exit-code 1 --python build_mount.py.
An optional -- <output-directory> overrides the directory containing the script.
The same source is embedded in the .blend text editor for future adjustments.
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


FOOT = 35.53212
PLATE = 6.0
GRIP = 18.0
PIN_DEPTH = 10.0
PIN_TRAVEL = 2.0
NOMINAL_ROD = 20.0
JAW_BACK = 20.5
PARTING = 2.0
SCREW_X = 17.5
M4_CLEARANCE = 4.6
M3_CLEARANCE = 3.6
BED_JAW_OFFSET = -49.0
VARIANTS = {"pin8": 8.6, "pin6": 6.7}
SOURCE = Path(__file__).resolve() if "__file__" in globals() else None
OUTPUT = Path(sys.argv[sys.argv.index("--") + 1]) if "--" in sys.argv else (
    SOURCE.parent if SOURCE and SOURCE.exists() else Path(bpy.path.abspath("//")))


def arc(cx, cy, radius, start, end, count):
    return [(cx + radius * math.cos(math.radians(start + (end-start)*i/count)),
             cy + radius * math.sin(math.radians(start + (end-start)*i/count)))
            for i in range(count+1)]


def cubic(p0, p1, p2, p3, count):
    result = []
    for i in range(count+1):
        t = i/count
        s = 1-t
        result.append(tuple(s**3*p0[j]+3*s*s*t*p1[j]+3*s*t*t*p2[j]+t**3*p3[j]
                            for j in (0,1)))
    return result


def plate_outline():
    ear = arc(FOOT, FOOT, 7, -45, 135, 36)
    sector = cubic((26.5,0), (26.5,13), (31.4,21.5), ear[0], 15)
    sector += ear[1:]
    sector += cubic(ear[-1], (21.5,31.4), (13,26.5), (0,26.5), 15)[1:]
    poly = []
    for i in range(4):
        poly.extend(sector[:-1])
        sector = [(-y,x) for x,y in sector]
    return poly


def prism(name, outline, start, end, axis="Z"):
    def xyz(x, y, t):
        if axis == "Y":
            return (x,t,y)
        if axis == "X":
            return (t,x,y)
        return (x,y,t)
    n = len(outline)
    verts = [xyz(x,y,t) for t in (start,end) for x,y in outline]
    faces = [tuple(reversed(range(n))), tuple(range(n,2*n))]
    faces += [(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def apply(obj, mod):
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.modifier_apply(modifier=mod.name)


def edge_break(obj, width):
    bevel = obj.modifiers.new("Rounded printed edges", "BEVEL")
    bevel.width = width
    bevel.segments = 3
    bevel.limit_method = "ANGLE"
    bevel.angle_limit = math.radians(35)
    apply(obj, bevel)


def boolean(target, tool, operation):
    mod = target.modifiers.new(tool.name, "BOOLEAN")
    mod.solver = "EXACT"
    mod.operation = operation
    mod.object = tool
    apply(target, mod)
    bpy.data.objects.remove(tool, do_unlink=True)


def jaw_outline(side):
    # A 90 degree V contacts a round tip on two flats. The gap allows adjustment.
    apex = NOMINAL_ROD / math.sqrt(2)
    flank = apex - PARTING
    outline = [(-21,PARTING),(-flank,PARTING),(0,apex),(flank,PARTING),(21,PARTING)]
    outline += arc(21,5,3,-90,0,8)[1:]
    outline += arc(21,JAW_BACK-3,3,0,90,8)
    outline += arc(-21,JAW_BACK-3,3,90,180,8)
    outline += arc(-21,5,3,180,270,8)[:-1]
    return [(x,side*y) for x,y in outline]


def pin_slot(diameter, center_z):
    half = PIN_TRAVEL / 2
    r = diameter / 2
    return arc(0,center_z+half,r,0,180,40) + arc(0,center_z-half,r,180,360,40)


def holes_y(obj, diameter, center_z):
    for x in (-SCREW_X, SCREW_X):
        circle = arc(x,center_z,M4_CLEARANCE/2,0,360,72)[:-1]
        boolean(obj,prism("Clamp screw clearance",circle,-26,26,"Y"),"DIFFERENCE")
    boolean(obj,prism("Retaining pin slot",pin_slot(diameter,center_z),-26,26,"Y"),"DIFFERENCE")


def color(name, rgba):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*rgba,1)
    return mat


def make_parts(variant, diameter, materials):
    plate = prism("Plate + fixed V jaw", plate_outline(),0,PLATE)
    edge_break(plate,.55)
    fixed = prism("Fixed jaw",jaw_outline(1),PLATE-.8,PLATE+GRIP)
    edge_break(fixed,.48)
    boolean(plate,fixed,"UNION")
    # Ribs stay clear of the central metal pin head and the M4 washers.
    for x in (-9,9):
        yz = [(JAW_BACK-.65,PLATE-.65),(28,PLATE-.65),(JAW_BACK-.65,PLATE+12.5)]
        rib = prism("Fixed jaw gusset",yz,x-2,x+2,"X")
        boolean(plate,rib,"UNION")
    for x in (-FOOT,FOOT):
        for y in (-FOOT,FOOT):
            circle = arc(x,y,M3_CLEARANCE/2,0,360,72)[:-1]
            boolean(plate,prism("M3 standoff hole",circle,-1,PLATE+1),"DIFFERENCE")
    holes_y(plate,diameter,PLATE+PIN_DEPTH)
    jaw = prism("Removable V jaw",jaw_outline(-1),0,GRIP)
    edge_break(jaw,.48)
    holes_y(jaw,diameter,PIN_DEPTH)
    for part, name, mat in zip((plate,jaw),("Plate","Jaw"),materials):
        part.name = f"{variant} | {name}"
        part.data.materials.append(mat)
    return plate,jaw


def triangulation(obj):
    mesh = obj.data
    mesh.calc_loop_triangles()
    coords = [tuple(v.co) for v in mesh.vertices]
    return coords,[tuple(tri.vertices) for tri in mesh.loop_triangles]


def stl(path, verts, triangles):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as stream:
        stream.write(b"RVMARINEPAT to Yahboom - millimetres".ljust(80,b" "))
        stream.write(struct.pack("<I",len(triangles)))
        for face in triangles:
            a,b,c = [Vector(verts[i]) for i in face]
            normal = (b-a).cross(c-a).normalized()
            stream.write(struct.pack("<12fH",*normal,*a,*b,*c,0))


def package_3mf(path, meshes):
    ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    model = ET.Element("model", {"xmlns":ns,"unit":"millimeter","xml:lang":"en-US"})
    resources = ET.SubElement(model,"resources")
    build = ET.SubElement(model,"build")
    for i,(name,(verts,triangles)) in enumerate(meshes.items(),1):
        obj = ET.SubElement(resources,"object", {"id":str(i),"type":"model","name":name})
        mesh = ET.SubElement(obj,"mesh")
        vertices = ET.SubElement(mesh,"vertices")
        for v in verts:
            ET.SubElement(vertices,"vertex",{axis:format(value,".9g") for axis,value in zip("xyz",v)})
        faces = ET.SubElement(mesh,"triangles")
        for a,b,c in triangles:
            ET.SubElement(faces,"triangle",{"v1":str(a),"v2":str(b),"v3":str(c)})
        attr = {"objectid":str(i)}
        if name == "jaw":
            attr["transform"] = f"1 0 0 0 1 0 0 0 1 0 {BED_JAW_OFFSET} 0"
        ET.SubElement(build,"item",attr)
    with zipfile.ZipFile(path,"w",zipfile.ZIP_DEFLATED) as pkg:
        pkg.writestr("[Content_Types].xml",'<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        pkg.writestr("_rels/.rels",'<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="r0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        pkg.writestr("3D/3dmodel.model", ET.tostring(model,encoding="utf-8",xml_declaration=True))


def pin_gauge():
    # Both test holes deliberately use the same clearances as the actual clamps.
    # The unbroken long edge is 10 mm from their axes and 18 mm from the other edge.
    outline = [(-17,-10),(17,-10),(19,-8),(19,6),(17,8),(-17,8),(-19,6),(-19,-8)]
    obj = prism("Pin gauge | small and large",outline,0,3)
    for x,diameter in [(-8,VARIANTS["pin6"]),(8,VARIANTS["pin8"])]:
        bore = arc(x,0,diameter/2,0,360,72)[:-1]
        boolean(obj,prism("Clearance sample",bore,-1,4),"DIFFERENCE")
    verts,tris = triangulation(obj)
    stl(OUTPUT/"pin_gauge.stl",verts,tris)
    bpy.data.objects.remove(obj,do_unlink=True)


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = .001
    scene.unit_settings.length_unit = "MILLIMETERS"
    mats = (color("Plate / petroleum blue",(.075,.37,.52)),color("Jaw / amber",(.87,.38,.095)))
    for variant,d in VARIANTS.items():
        parts = make_parts(variant,d,mats)
        meshes = dict(zip(("plate","jaw"),map(triangulation,parts)))
        for name,(v,t) in meshes.items():
            stl(OUTPUT/"STL"/variant/(name+".stl"),v,t)
        package_3mf(OUTPUT/(variant+".3mf"),meshes)
        group = bpy.data.collections.new(f"{variant} - {d:g} mm pin clearance")
        scene.collection.children.link(group)
        for part in parts:
            for old in list(part.users_collection):
                old.objects.unlink(part)
            group.objects.link(part)
        parts[1].location.z = PLATE
        group.hide_viewport = variant != "pin8"
        group.hide_render = variant != "pin8"
    pin_gauge()
    if SOURCE and SOURCE.exists():
        source_text = bpy.data.texts.load(str(SOURCE))
        source_text.name = "Rebuild mount.py"
        source_text.filepath = ""
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            space = area.spaces.active
            space.clip_end = 5000
            space.region_3d.view_distance = 160
            space.region_3d.view_location = (0,0,8)
            space.region_3d.view_rotation = Vector((-87,128,-104)).to_track_quat("-Z","Y")
            space.region_3d.view_perspective = "ORTHO"
            space.overlay.show_overlays = False
            space.shading.color_type = "MATERIAL"
            space.shading.show_cavity = True
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(OUTPUT/"Yahboom_mount.blend"),compress=True)


if __name__ == "__main__":
    main()
