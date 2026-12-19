"""Common millimetre mesh construction and print export functions."""


import math
import struct
import zipfile
from xml.etree import ElementTree as ET
import bmesh
import bpy
from mathutils import Vector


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
        f.write(b"Roomba 675 two-screw Pi shelf - millimeters".ljust(80,b" ")+struct.pack("<I",len(faces)))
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


def rect(x0, y0, x1, y1, trim=0):
    points = [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
    return rounded(points, trim, 5) if trim else points


def join_solid(obj, tool):
    mod = obj.modifiers.new("Join solid", "BOOLEAN")
    mod.operation, mod.solver, mod.object = "UNION", "EXACT", tool
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool, do_unlink=True)


def disc(x, y, diameter):
    return slot(x, y, diameter)


def diagonal_slot(x, y, d, travel, heading):
    c, s = math.cos(heading), math.sin(heading)
    return [(x+c*u-s*v, y+s*u+c*v) for u,v in slot(0,0,d,travel)]


def make_shoe(name,thickness,group,mat):
    # In print orientation, the broad bearing face rests on the bed, guide facing up.
    shoe=prism(name,rect(-12,-6,12,6,1.5),0,thickness,group=group)
    join_solid(shoe,prism("Guide",rect(-8.6,-5,8.6,5,1.25),thickness-.3,thickness+1))
    cut(shoe,slot(0,0,3.5,14),-1,thickness+2)
    return paint(shoe,mat)


def duplicate(obj,group,name):
    other=obj.copy()
    other.name=name
    group.objects.link(other)
    return other


def symbolic_part(name,profile,lo,hi,group,mat):
    obj=prism(name,profile,lo,hi,group=group)
    return paint(obj,mat)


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
        return mesh_on_bed(obj,"flat")
    # Right-hand rotations; the largest outside face is down on each riser.
    points=[]
    for v in obj.data.vertices:
        x,y,z=v.co
        points.append((y,z,x) if orientation=="left" else (y,-z,-x))
    low=[min(p[i] for p in points) for i in range(3)]
    points=[tuple(p[i]-low[i] for i in range(3)) for p in points]
    obj.data.calc_loop_triangles()
    return points,[tuple(t.vertices) for t in obj.data.loop_triangles]
