"""Build the editable photo-based Lab 7 map, its plan and its MuJoCo scene."""
from dataclasses import dataclass
from pathlib import Path
import argparse
import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
COLORS = dict(blue="#4d48a9", yellow="#e7ab22", green="#238455", red="#bb4250")
INK = "#172e39"
MUTED = "#536b73"
TEAL = "#006c78"
ARM = "#604477"

# OpenCV DICT_APRILTAG_36h11 payloads, full outer black border added below.
# The 180-degree artwork convention is for the model. Physical roll is unknown.
ARTWORK = {
    1: ("110110", "010111", "111100", "011000", "101101", "001001"),
    2: ("110111", "010010", "100000", "001001", "000100", "001110"),
    3: ("111001", "000111", "100111", "101001", "110010", "011000"),
    4: ("111010", "111100", "101111", "001010", "100000", "100010"),
    5: ("111100", "110001", "110110", "101011", "001110", "101100"),
    6: ("000001", "010110", "101001", "011101", "000010", "000101"),
}


def cross2(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


def rect(a, b):
    return [*np.minimum(a, b), *np.maximum(a, b)]


def rounded(values):
    return [round(float(v), 5) for v in values]


@dataclass
class Edge:
    name: str
    a: np.ndarray
    b: np.ndarray
    bands: list

    @property
    def t(self):
        return (self.b - self.a) / np.linalg.norm(self.b - self.a)

    @property
    def n(self):
        return np.array([-self.t[1], self.t[0]])

    def point(self, fraction):
        return self.a + fraction * (self.b - self.a)


class Field:
    def __init__(self, data):
        self.data = data
        self.pitch = float(data["scale"]["stud_pitch_m"])
        lane = float(data["scale"]["nominal_lane_width_studs"])
        if not math.isfinite(lane) or lane <= 0:
            raise ValueError("The common lane width must be positive")
        self.lane_width_m = self.pitch * lane
        self.width = self.pitch * data["scale"]["wall_thickness_studs"]
        self.axes = {}
        for axis, anchors in data["axes_studs"].items():
            fixed = {key: float(v) for key, v in anchors.items() if isinstance(v, (int, float))}
            fixed.update({key: float(v["m"]) / self.pitch for key, v in anchors.items()
                          if isinstance(v, dict) and "m" in v})
            derived = {key: fixed[v["from"]] + lane * v["widths"]
                       for key, v in anchors.items() if isinstance(v, dict) and "from" in v}
            self.axes[axis] = {**fixed, **derived}
        self.stations = {}
        for name, station in data["stations"].items():
            self.stations[name] = {**station}
            for key in ("work_area", "arm", "camera", "inlet", "outlet"):
                if key + "_m" in station:
                    value = np.asarray(station[key + "_m"], dtype=float)
                else:
                    value = self.grid(station[key + "_studs"])
                self.stations[name][key] = value
        rows = data["perimeter"]
        vertices = [self.grid([self.axes["x"][u], self.axes["y"][v]])
                    for u, v in (r["from"] for r in rows)]
        self.vertices = np.array(vertices)
        successors = vertices[1:] + vertices[:1]
        self.edges = [Edge(r["id"], a, b, r["bands"]) for r, a, b in zip(rows, vertices, successors)]
        if self.pitch <= 0 or self.width <= 0 or sum(cross2(a, b) for a, b in zip(vertices, successors)) <= 0:
            raise ValueError("Pitch and thickness must be positive and the boundary counterclockwise")
        self.strips, self.joints, self.wall_rects = [], [], []
        for i, edge in enumerate(self.edges):
            if np.count_nonzero(np.abs(edge.b - edge.a) > 1e-10) != 1:
                raise ValueError(f"Expected a nonzero horizontal or vertical edge: {edge.name}")
            offset = -edge.n * self.width
            self.wall_rects.append(rect(edge.a, edge.b + offset))
            start = 0.0
            for end, color in edge.bands:
                if not (start < end <= 1 and color in COLORS):
                    raise ValueError(f"Invalid colour interval on {edge.name}")
                self.strips.append((edge.name, rect(edge.point(start), edge.point(end) + offset), color))
                start = end
            if start != 1:
                raise ValueError(f"Incomplete wall span on {edge.name}")
            previous = self.edges[i - 1]
            if cross2(previous.t, edge.t) > 0:
                joint = rect(edge.a, edge.a - (edge.n + previous.n) * self.width)
                self.joints.append((edge.name, joint, edge.bands[0][1]))
                self.wall_rects.append(joint)
        all_boxes = np.array(self.wall_rects)
        self.bounds = [*all_boxes[:, :2].min(axis=0), *all_boxes[:, 2:].max(axis=0)]
        by_name = {edge.name: edge for edge in self.edges}
        self.tags = []
        for tag in data["tags"]:
            edge = by_name[tag["wall"]]
            if not 0 < tag["at"] < 1:
                raise ValueError("Each tag must lie inside its named wall segment")
            self.tags.append((tag["id"], edge.point(tag["at"]), edge.n, edge))
        if sorted(t[0] for t in self.tags) != list(range(1, 7)):
            raise ValueError("Expected the six landmarks in the hand sketch")
        self.start = self.grid(data["start_xy_studs"])
        tape = data["finish_zone_mark"]
        self.tape = [self.grid([self.axes["x"][tape[k]], tape["y_studs"]])
                     for k in ("from_x", "to_x")]

    def grid(self, xy):
        return np.asarray(xy, dtype=float) * self.pitch

    def span(self, axis, left, right):
        return abs(self.axes[axis][right] - self.axes[axis][left]) * self.pitch


def geometry_yaml(f):
    colored = f.strips + f.joints
    height = f.data["tag_artwork"]["nominal_center_height_m"]
    model_tags = {}
    for number, xy, normal, _ in f.tags:
        half_yaw = (math.atan2(normal[1], normal[0]) + math.pi/2) / 2
        c, s = math.cos(half_yaw) / math.sqrt(2), math.sin(half_yaw) / math.sqrt(2)
        model_tags[str(number)] = rounded([*xy, height, c, s, s, c])
    geo = {"map": {"bounds": rounded(f.bounds), "walls": [rounded(r) for _,r,_ in colored],
                   "wall_colors": [COLORS[col] for _,_,col in colored],
                   "wall_height_m": f.data["visual_dimensions_m"]["low_wall_height"],
                   "start": [*rounded(f.start), f.data["frame"]["initial_yaw_deg"]],
                   "finish_line": [rounded(p) for p in f.tape]},
           "nominal_tag_world_poses": model_tags,
           "walkable_inner_boundary_xy_m": [rounded(p) for p in f.vertices],
           "tag_wall_centers": {i: {"wall": e.name, "xy_m": rounded(p),
                                   "inward_normal_xy": rounded(n),
                                   "surveyed_z_m": None, "surveyed_quat_xyzw": None}
                                for i, p, n, e in f.tags},
           "stations": {name: {"ip_from_sketch": st.get("ip_from_sketch", st.get("robot_ip")),
                               "arm_symbol_xy_m": rounded(st["arm"]),
                               "camera_symbol_xy_m": [rounded(p) for p in st["camera"]],
                               "estimated_ground_projection_of_inlet_m": rounded(st["inlet"]),
                               "estimated_ground_projection_of_outlet_m": rounded(st["outlet"])}
                        for name, st in f.stations.items()}}
    class CompactLists(yaml.SafeDumper):
        pass
    def sequence(dumper, items):
        inline = all(isinstance(i, (int, float)) for i in items)
        return dumper.represent_sequence("tag:yaml.org,2002:seq", items, flow_style=inline)
    CompactLists.add_representer(list, sequence)
    return ("# Geometry only. The map keys follow the Lab7_Vacuum coordinate convention.\n"
            "# Nominal tag poses support simulation. Individual field measurements can override them.\n"
            + yaml.dump(geo, Dumper=CompactLists, sort_keys=False, allow_unicode=True, width=115))


def fmt(value):
    if isinstance(value, str):
        return value
    return " ".join(f"{float(v):.7g}" for v in np.atleast_1d(value))


def node(parent, tag, **attributes):
    return ET.SubElement(parent, tag, {k: fmt(v) for k, v in attributes.items()})


def rgba(hexcode, alpha=1):
    return [*(int(hexcode[i:i+2], 16) / 255 for i in (1, 3, 5)), alpha]


def add_chute_mesh(assets, name, centers, radius):
    # The tube bends in a vertical plane. Both lips are open in the rendered mesh.
    axes = np.diff(centers, axis=0)
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    tangents = np.vstack((axes[0], axes[:-1] + axes[1:], axes[-1]))
    tangents /= np.linalg.norm(tangents, axis=1)[:, None]
    dx, dy = centers[-1, :2] - centers[0, :2]
    side = np.array([-dy, dx, 0]) / math.hypot(dx, dy)
    sectors = 24
    angles = np.arange(sectors) * 2 * np.pi / sectors
    rings = []
    faces = []
    for center, tangent in zip(centers, tangents):
        radial = np.outer(np.cos(angles), side) + np.outer(np.sin(angles), np.cross(tangent, side))
        rings.extend([center + radial * radius, center + radial * (radius * .91)])

    def join(first_ring, second_ring):
        for k in range(sectors):
            following = (k + 1) % sectors
            a, b = first_ring * sectors + k, first_ring * sectors + following
            c, d = second_ring * sectors + following, second_ring * sectors + k
            faces.extend([[a, b, c], [a, c, d]])

    for k in range(0, len(rings) - 2, 2):
        join(k, k + 2)
        join(k + 3, k + 1)
    join(1, 0)
    join(len(rings) - 2, len(rings) - 1)
    node(assets, "mesh", name=name, vertex=np.asarray(rings).ravel(), face=np.asarray(faces).ravel())


def model_xml(f):
    root = ET.Element("mujoco", model="Lab 7 photographed maze")
    node(root, "compiler", angle="degree")
    node(root, "option", gravity=[0, 0, -9.81])
    center = (np.array(f.bounds[0:2]) + f.bounds[2:4]) / 2
    node(root, "statistic", center=[*center, .18], extent=max(np.array(f.bounds[2:4])-f.bounds[:2])*.64)
    visual = node(root, "visual")
    node(visual, "global", offwidth=1120, offheight=800, azimuth=102, elevation=-57)
    node(visual, "headlight", ambient=[.36,.36,.36], diffuse=[.29,.29,.29], specular=[.04,.04,.04])
    default = node(root, "default")
    node(default, "geom", friction=[.8,.01,.001])
    assets = node(root, "asset")
    world = node(root, "worldbody")
    node(world, "light", pos=[center[0]-2, center[1]-1.2, 5], dir=[.2,.15,-1], directional="true",
         diffuse=[.60,.59,.57], specular=[.08,.08,.08])
    node(world, "light", pos=[center[0]+2, center[1]+1.5, 3], dir=[-.3,-.1,-1], castshadow="false",
         diffuse=[.24,.25,.27], specular=[.04,.04,.04])
    scale = max(np.array(f.bounds[2:4]) - f.bounds[:2])
    node(world, "camera", name="overhead", pos=[*center, scale*1.72], xyaxes=[1,0,0,0,1,0], fovy=42)
    eye = np.r_[center + np.array([1.45,-2.65])*scale/3.2, scale*1.22]
    forward = np.r_[center,.05] - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward,[0,0,1])
    right /= np.linalg.norm(right)
    up = np.cross(right,forward)
    node(world, "camera", name="overview", pos=eye, xyaxes=[*right,*up], fovy=50)
    def geom(name, kind, *, parent=world, solid=False, **kwargs):
        return node(parent, "geom", name=name, type=kind, contype=int(solid),
                    conaffinity=int(solid), **kwargs)
    geom("floor","plane",solid=True,pos=[*center,-.001],size=[scale*4,scale*4,.08],
         rgba=[.55,.54,.51,1])
    dims=f.data["visual_dimensions_m"]
    h=dims["low_wall_height"]
    def box_rect(name, rect_xy, height, col, solid=True):
        lo,hi=np.array(rect_xy[:2]),np.array(rect_xy[2:])
        geom(name,"box",solid=solid,pos=[*((lo+hi)/2),height/2],size=[*((hi-lo)/2),height/2],rgba=rgba(COLORS[col]))
    for i,(name,r,col) in enumerate(f.strips+f.joints):
        box_rect(f"wall_{name}_{i}",r,h,col)
    # Flat wall tops carry two rows of studs. They are visual details only.
    for edge in f.edges:
        length=np.linalg.norm(edge.b-edge.a)
        count=max(1,round(length/f.pitch))
        for j in range(count):
            u=(j+.5)/count
            col=next(c for end,c in edge.bands if u<=end)
            for row in range(2):
                xy=edge.point(u)-edge.n*((row+.5)*f.width/2)
                geom(f"stud_{edge.name}_{j}_{row}","cylinder",pos=[*xy,h+.002],size=[f.pitch*.33,.004],
                     rgba=rgba(COLORS[col]),group=2)
    art=f.data["tag_artwork"]
    black=art["nominal_black_square_m"]
    z=art["nominal_center_height_m"]
    for i,xy,n,edge in f.tags:
        u=next(tag["at"] for tag in f.data["tags"] if tag["id"]==i)
        c=next(c for end,c in edge.bands if u<=end)
        # At the red junction tag the tall brick panel can overhang the low return wall.
        tangent=np.array([-n[1],n[0]])
        tower=node(world,"body",name=f"tag_panel_{i}",pos=[*xy,0],xyaxes=[*tangent,0,0,0,1])
        H=dims["raised_tag_wall_height"]
        geom(f"raised_backing_{i}","box",parent=tower,solid=True,pos=[0,H/2,-f.width/2],
             size=[max(black*.76,f.width), H/2, f.width/2],rgba=rgba(COLORS[c]))
        geom(f"paper_{i}","box",parent=tower,pos=[0,z,.001],size=[black*.72,black*.78,.00065],rgba=[.99,.99,.98,1])
        geom(f"black_border_{i}","box",parent=tower,pos=[0,z,.0022],size=[black/2,black/2,.00045],rgba=[.025,.025,.026,1])
        side=black/8
        for row,bits in enumerate(ARTWORK[i]):
            for col,bit in enumerate(bits):
                if bit=="1":
                    geom(f"white_{i}_{row}_{col}","box",parent=tower,
                         pos=[(col-2.5)*side,z+(2.5-row)*side,.0030],
                         size=[side*.5,side*.5,.00020],rgba=[.99,.99,.98,1])
    p0,p1=f.tape
    geom("finish_zone_floor_tape","box",pos=[*((p0+p1)/2),.0008],size=[(p1[0]-p0[0])/2,.009,.0008],rgba=[.97,.95,.77,1])
    for j,angle in enumerate([45,-45]):
        geom(f"start_x_{j}","box",pos=[*f.start,.0015],size=[.071,.011,.0008],
             euler=[0,0,angle],rgba=rgba("#bc3a24"))
    Z=dims["bench_height"]
    for station,st in f.stations.items():
        l,r=st["work_area"][:2],st["work_area"][2:]
        geom(f"bench_{station}","box",pos=[*((l+r)/2),Z],size=[*((r-l)/2),.015],rgba=[.64,.74,.73,.38],group=1)
        for j,(u,v) in enumerate([(.07,.12),(.07,.88),(.93,.12),(.93,.88)]):
            leg=l+(r-l)*[u,v]
            geom(f"leg_{station}_{j}","box",pos=[*leg,Z/2],size=[.015,.015,Z/2],rgba=[.38,.46,.46,1],group=1)
        xy=st["arm"]
        geom(f"arm_square_{station}","box",pos=[*xy,Z+.026],size=[.077,.077,.013],rgba=rgba(ARM),group=1)
        geom(f"arm_base_{station}","cylinder",pos=[*xy,Z+.055],size=[.052,.024],rgba=[.86,.85,.89,1],group=1)
        for j,xy in enumerate(st["camera"]):
            geom(f"camera_symbol_{station}_{j+1}","box",pos=[*xy,Z+.04],size=[.042,.034,.023],rgba=rgba(TEAL),group=1)
        a,b=st["inlet"],st["outlet"]
        outlet_z=dims["chute_outlet_height"]
        path=np.array([[*a,Z+.14],[*a,Z-.10],[*(a+.45*(b-a)),.39],[*b,outlet_z]])
        mesh_name = f"chute_surface_{station}"
        add_chute_mesh(assets, mesh_name, path, dims["chute_diameter"]/2)
        geom(f"chute_{station}","mesh",mesh=mesh_name,rgba=[.12,.15,.16,1],group=1)
    ET.indent(root,space="  ")
    return ET.tostring(root,encoding="unicode")+"\n"



def draw_plan(f, destination):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Polygon, Circle
    from matplotlib.ticker import MultipleLocator, FuncFormatter

    pale="#f3f6f4"
    plt.rcParams.update({"font.family":"DejaVu Sans","font.size":9.5,"axes.unicode_minus":False})
    fig=plt.figure(figsize=(13.6,8.1),facecolor="white")
    fig.text(.068,.941,"Lab 7  /  Maze floor plan",fontsize=25,fontweight="bold",color=INK)
    fig.text(.069,.905,"Wall layout from field photographs, the annotated sketch and measured drive distances",
             fontsize=10.5,color=MUTED)
    ax=fig.add_axes([.067,.13,.59,.72])
    ax.set_aspect("equal",adjustable="box")
    ax.set_facecolor(pale)
    lo=np.array(f.bounds[:2]); hi=np.array(f.bounds[2:])
    ax.set_xlim(lo[0]-.16,hi[0]+.23)
    ax.set_ylim(lo[1]-.18,hi[1]+.18)
    ax.add_patch(Polygon(f.vertices,closed=True,facecolor="#ffffff",edgecolor="none",zorder=0))
    for axis in (ax.xaxis,ax.yaxis):
        axis.set_major_locator(MultipleLocator(.5))
        axis.set_minor_locator(MultipleLocator(.25))
        axis.set_major_formatter(FuncFormatter(lambda x,_: "0" if abs(x)<1e-9 else f"{x:.1f}"))
    ax.grid(which="major",color="#cfdbd7",lw=.65,alpha=.8)
    ax.grid(which="minor",color="#dde7e3",lw=.35,alpha=.8)
    for spine in ax.spines.values(): spine.set_edgecolor("#c0cfca")
    ax.tick_params(length=3,colors=MUTED,labelsize=8)
    ax.tick_params(which="minor",length=0)
    ax.set_xlabel("x  (m)",color=MUTED)
    ax.set_ylabel("y  (m)",color=MUTED)
    for name,st in f.stations.items():
        l,r=st["work_area"][:2],st["work_area"][2:]
        ax.add_patch(Rectangle(l,*(r-l),facecolor="#e6e9e5",edgecolor="#a4b1ac",
                               linestyle=(0,(3.5,3.0)),linewidth=.8,zorder=2))
        u,v={"A":(.75,.39),"B":(.28,.55),"C":(.62,.18)}[name]
        p=l+(r-l)*[u,v]
        ax.text(*p,name,fontsize=21,color="#687e77",fontweight="bold",ha="center",va="center",zorder=3)
        for cp in st["camera"]:
            ax.scatter(*cp,s=39,marker="s",facecolors="white",edgecolors=TEAL,lw=1.45,zorder=8)
        ap=st["arm"]
        ax.scatter(*ap,s=91,marker="s",facecolors="white",edgecolors=ARM,lw=1.45,zorder=8)
        ax.scatter(*ap,s=30,marker="o",facecolors="none",edgecolors=ARM,lw=1.2,zorder=9)
    for name,r,c in f.strips+f.joints:
        x,y,X,Y=r
        ax.add_patch(Rectangle((x,y),X-x,Y-y,facecolor=COLORS[c],edgecolor=COLORS[c],lw=.3,zorder=4))
    for st in f.stations.values():
        a,b=st["inlet"],st["outlet"]
        ax.plot([a[0],b[0]],[a[1],b[1]],lw=3.4,color="#3e4749",solid_capstyle="round",zorder=5)
        ax.add_patch(Circle(b,.040,facecolor="white",edgecolor="#303e43",lw=1.9,zorder=6))
    for number,point,normal,_ in f.tags:
        tangent=np.array([-normal[1],normal[0]])
        a,b=point-tangent*.049,point+tangent*.049
        ax.plot([a[0],b[0]],[a[1],b[1]],color="#ffffff",lw=4.8,zorder=7)
        ax.plot([a[0],b[0]],[a[1],b[1]],color=INK,lw=2,zorder=8)
        end=point+.093*normal
        ax.annotate("",xy=end,xytext=point+.009*normal,
                    arrowprops=dict(arrowstyle="-|>",color=INK,lw=1.0,mutation_scale=9,shrinkA=0,shrinkB=0),zorder=8)
        delta={1:(7,-10),2:(-8,-6),3:(0,-6),4:(6,-4),5:(0,-28),6:(-2,6)}[number]
        align={1:"left",2:"right",3:"center",4:"left",5:"center",6:"center"}[number]
        ax.annotate(f"ID {number}",end,xytext=delta,textcoords="offset points",ha=align,va="center",
                    fontsize=8.1,fontweight="bold",color=INK,zorder=10,
                    bbox=dict(boxstyle="round,pad=.18",facecolor="white",edgecolor="none",alpha=.92))
    p0,p1=f.tape
    ax.plot([p0[0],p1[0]],[p0[1],p1[1]],color="#ac7b39",linestyle=(0,(3,2)),lw=1.5,zorder=7)
    ax.annotate("Finish Zone tape",((p0[0]+p1[0])/2,p0[1]),xytext=(0,9),textcoords="offset points",fontsize=7,
                color="#835914",ha="center",zorder=10,bbox=dict(fc="white",ec="none",pad=1,alpha=.9))
    ax.scatter(*f.start,marker="x",s=71,lw=2.8,color="#b44030",zorder=10)
    theta=math.radians(f.data["frame"]["initial_yaw_deg"]);d=np.array([math.cos(theta),math.sin(theta)])
    ax.annotate("",xy=f.start+.18*d,xytext=f.start+.05*d,
                arrowprops=dict(arrowstyle="-|>",color="#b44030",lw=1.5,mutation_scale=12),zorder=9)
    ax.annotate("START",f.start,xytext=(0,-8),textcoords="offset points",ha="center",va="center",
                fontsize=8,color="#ac3324",fontweight="bold",zorder=10)
    # The scale bar occupies the open page margin above the west arm of the course.
    sx=lo[0]+.18; sy=hi[1]-.24
    ax.plot([sx,sx+.5],[sy,sy],lw=2.2,color=INK,zorder=7,solid_capstyle="butt")
    for x in (sx,sx+.25,sx+.5): ax.plot([x,x],[sy-.026,sy+.026],color=INK,lw=1,zorder=7)
    ax.text(sx+.25,sy+.056,"0.50 m",fontsize=8,ha="center",color=INK)
    panel=fig.add_axes([.675,.14,.275,.70]);panel.axis("off")
    panel.set_xlim(0,1);panel.set_ylim(0,1)
    def text(x,y,s,**kw): panel.text(x,y,s,transform=panel.transAxes,**kw)
    def rule(y): panel.plot([0,1],[y,y],transform=panel.transAxes,lw=.75,color="#cad6d1")
    def title(y,s): text(0,y,s,fontsize=12,fontweight="bold",color=INK,va="center")
    title(.975,"Map symbols")
    legends=[("empty","Workstation camera"),("arm","Robot arm base"),("tube","Chute outlet on the floor plan"),
             ("tag","Tag face and inward normal"),("tape","Floor tape across the start bay")]
    for row,(kind,s) in enumerate(legends):
        y=.908-row*.063;x=.041
        if kind in {"empty","arm"}:
            color=TEAL if kind=="empty" else ARM
            panel.scatter(x,y,marker="s",s=75,facecolors="white",edgecolors=color,lw=1.4)
            if kind=="arm": panel.scatter(x,y,marker="o",s=22,facecolors="none",edgecolors=color,lw=1.2)
        elif kind=="tube":
            panel.plot([x-.027,x],[y+.012,y],color="#3e4749",lw=3)
            panel.scatter(x,y,marker="o",s=41,facecolors="white",edgecolors="#303e43",lw=1.6)
        elif kind=="tag":
            panel.plot([x-.022,x-.022],[y-.012,y+.012],color=INK,lw=2)
            panel.annotate("",(x+.035,y),(x-.015,y),arrowprops=dict(arrowstyle="-|>",lw=1,color=INK,mutation_scale=9))
        else: panel.plot([x-.028,x+.031],[y,y],color="#ac7b39",ls=(0,(3,2)),lw=1.5)
        text(.11,y,s,va="center",fontsize=9.1,color=INK)
    rule(.596);title(.545,"Estimated dimensions")
    extent=np.array(f.bounds[2:])-f.bounds[:2]
    spans=[("Typical clear road width",f"~{f.lane_width_m:.2f} m"),
           ("Brick wall thickness",f"~{f.width:.2f} m"),
           ("Overall wall footprint",f"~{extent[0]:.1f} × {extent[1]:.1f} m")]
    for j,(name,value) in enumerate(spans):
        y=.475-.064*j
        text(0,y,name,fontsize=9.1,color=INK,va="center")
        text(1,y,value,fontsize=10,color=INK,va="center",ha="right",fontweight="bold")
    rule(.29);title(.24,"Scale and orientation")
    text(0,.18,f"Working stud pitch   {f.pitch*100:.1f} cm",fontsize=9.1,color=INK)
    text(0,.118,"Origin at X. Up follows the sketch.",fontsize=9.1,color=MUTED)
    text(0,.04,"Straight lanes share one nominal width.\nDevice and chute positions are approximate.",
         fontsize=8.8,color=MUTED,va="center",linespacing=1.5)
    fig.text(.069,.043,"Field reconstruction   /   measured centre-line runs and estimated road width",fontsize=8.5,color=MUTED)
    fig.savefig(destination,dpi=150,facecolor="white")
    plt.close(fig)


def render_overview(scene_path, image_path):
    import mujoco
    from PIL import Image

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=720, width=1050, max_geom=10000) as renderer:
        renderer.update_scene(data, camera="overview")
        Image.fromarray(renderer.render()).save(image_path)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input",type=Path,default=HERE/"maze.yaml")
    parser.add_argument("--output-dir",type=Path,default=HERE)
    parser.add_argument("--render", action="store_true", help="Also render the 3D overview with MuJoCo")
    args=parser.parse_args()
    f=Field(yaml.safe_load(args.input.read_text(encoding="utf-8")))
    args.output_dir.mkdir(parents=True,exist_ok=True)
    scene_path = args.output_dir/"lab7_maze.xml"
    scene_path.write_text(model_xml(f),encoding="utf-8")
    (args.output_dir/"map_geometry.yaml").write_text(geometry_yaml(f),encoding="utf-8")
    draw_plan(f,args.output_dir/"lab7_maze_plan.png")
    if args.render:
        render_overview(scene_path, args.output_dir/"lab7_maze_3d.png")


if __name__=="__main__":
    main()
