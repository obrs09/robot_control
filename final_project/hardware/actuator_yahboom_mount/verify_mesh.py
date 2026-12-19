"""Independently check a printable STL and its 3MF counterpart using Python 3."""

import argparse
from collections import Counter, defaultdict, deque
from itertools import product
import math
from pathlib import Path
import struct
import sys
from xml.etree import ElementTree
from zipfile import ZipFile


class InvalidMesh(ValueError):
    pass


def read_stl(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise InvalidMesh(f"{path.name} has an incomplete STL header")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + count * 50:
        raise InvalidMesh(f"{path.name} binary STL triangle count does not match its length")
    return [tuple(row[i:i + 3] for i in (3, 6, 9))
            for row in struct.iter_unpack("<12fH", memoryview(data)[84:])]


def transform(triangle, values):
    if not values:
        return triangle
    matrix = [float(value) for value in values.split()]
    if len(matrix) != 12:
        raise InvalidMesh("Invalid 3MF transform")
    return tuple(tuple(sum(v[i] * matrix[i * 3 + j] for i in range(3)) + matrix[9 + j]
                       for j in range(3)) for v in triangle)


def read_3mf(path):
    with ZipFile(path) as archive:
        rels = ElementTree.fromstring(archive.read("_rels/.rels"))
        start = next((r.get("Target") for r in rels
                      if r.get("Type", "").endswith("/3dmodel")), None)
        if not start:
            raise InvalidMesh("No start model in 3MF package relationships")
        root = ElementTree.fromstring(archive.read(start.lstrip("/")))
    if root.get("unit", "millimeter") != "millimeter":
        raise InvalidMesh("3MF unit must be millimeter")
    ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    objects = {o.attrib["id"]: o for o in root.findall("m:resources/m:object", ns)}

    def triangles(obj_id, stack):
        if obj_id in stack:
            raise InvalidMesh("Cycle in 3MF components")
        obj = objects[obj_id]
        mesh = obj.find("m:mesh", ns)
        if mesh is None:
            for part in obj.findall("m:components/m:component", ns):
                for tri in triangles(part.attrib["objectid"], stack | {obj_id}):
                    yield transform(tri, part.get("transform"))
            return
        vertices = [tuple(float(v.attrib[a]) for a in "xyz")
                    for v in mesh.findall("m:vertices/m:vertex", ns)]
        for face in mesh.findall("m:triangles/m:triangle", ns):
            indices = [int(face.attrib[key]) for key in ("v1", "v2", "v3")]
            if not all(0 <= index < len(vertices) for index in indices):
                raise InvalidMesh("3MF triangle references an invalid vertex")
            yield tuple(vertices[index] for index in indices)

    return [transform(tri, item.get("transform")) for item in root.findall("m:build/m:item", ns)
            for tri in triangles(item.attrib["objectid"], set())]


def minus(a, b):
    return tuple(x - y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def analyze(triangles):
    if not triangles:
        raise InvalidMesh("Empty mesh")
    edges = defaultdict(list)
    vertices = set()
    volumes = []
    origin = triangles[0][0]
    for index, tri in enumerate(triangles):
        a, b, c = tri
        if not all(math.isfinite(v) for point in tri for v in point):
            raise InvalidMesh(f"Non-finite vertex in face {index}")
        area = cross(minus(b, a), minus(c, a))
        if math.hypot(*area) <= 1e-12:
            raise InvalidMesh(f"Degenerate face {index}")
        volumes.append(sum(x * y for x, y in zip(minus(a, origin), area)) / 6)
        vertices.update(tri)
        for p, q in ((a, b), (b, c), (c, a)):
            key = (p, q) if p < q else (q, p)
            edges[key].append((index, p < q))
    adjacency = [[] for _ in triangles]
    for edge, uses in edges.items():
        if len(uses) != 2:
            raise InvalidMesh(f"Open/nonmanifold edge {edge} used {len(uses)} times")
        (a, forward_a), (b, forward_b) = uses
        if forward_a == forward_b:
            raise InvalidMesh(f"Inconsistent winding on edge {edge}")
        adjacency[a].append(b)
        adjacency[b].append(a)
    unseen = set(range(len(triangles)))
    component_volumes = []
    while unseen:
        pending = deque([unseen.pop()])
        component = []
        while pending:
            face = pending.popleft()
            component.append(volumes[face])
            for neighbor in adjacency[face]:
                if neighbor in unseen:
                    unseen.remove(neighbor)
                    pending.append(neighbor)
        volume = math.fsum(component)
        if volume <= 0:
            raise InvalidMesh(f"Nonpositive component volume {volume:g} cubic mm")
        component_volumes.append(volume)
    coords = list(zip(*vertices))
    bounds = tuple(min(axis) for axis in coords) + tuple(max(axis) for axis in coords)
    return vertices, bounds, sorted(component_volumes)


def compare_triangles(stl, three_mf, tolerance=0.0002):
    # Use a spatial grid to match vertices despite STL float32 and XML rounding.
    grid = defaultdict(list)
    def key(v):
        return tuple(math.floor(x / tolerance) for x in v)
    for vertex in {v for face in stl for v in face}:
        grid[key(vertex)].append(vertex)
    matched = {}
    for vertex in {v for face in three_mf for v in face}:
        cell = key(vertex)
        candidates = (candidate for offset in product((-1, 0, 1), repeat=3)
                      for candidate in grid.get(tuple(i + j for i, j in zip(cell, offset)), ()))
        nearest = min(candidates, key=lambda p: math.dist(p, vertex), default=None)
        if nearest is None or math.dist(nearest, vertex) > tolerance:
            raise InvalidMesh(f"3MF vertex {vertex} has no matching STL vertex")
        matched[vertex] = nearest
    def orient(face):
        a, b, c = face
        return min((a, b, c), (b, c, a), (c, a, b))
    if Counter(orient(t) for t in stl) != Counter(orient(tuple(matched[v] for v in t))
                                                 for t in three_mf):
        raise InvalidMesh("STL and 3MF have different oriented triangles")


def cut(triangles, axis, position):
    """Intersect the solid with a plane and return 2D boundary segments."""
    remaining = [i for i in range(3) if i != axis]
    segments = []
    for face in triangles:
        ends = []
        for a, b in zip(face, face[1:] + face[:1]):
            if (a[axis] <= position) == (b[axis] <= position):
                continue
            t = (position - a[axis]) / (b[axis] - a[axis])
            ends.append(tuple(a[j] + t * (b[j] - a[j]) for j in remaining))
        if len(ends) == 2 and math.dist(*ends) > 1e-9:
            segments.append(ends)
    return segments


def bore_size(segments, center, diameter, straight_height=0, slack=0.12):
    """Measure void widths on two perpendicular chords, with material on both sides."""
    widths = []
    for axis in (0, 1):
        fixed = 1 - axis
        # Offset the test ray slightly to avoid landing on cylinder mesh vertices.
        ray = center[fixed] + 0.0137
        crossings = sorted(a[axis] + (b[axis] - a[axis]) * (ray - a[fixed]) / (b[fixed] - a[fixed])
                           for a, b in segments if (a[fixed] <= ray) != (b[fixed] <= ray))
        left = sum(x <= center[axis] for x in crossings)
        if len(crossings) % 2 or left % 2 or not 0 < left < len(crossings):
            raise InvalidMesh(f"Missing enclosed bore at {center}")
        low, high = crossings[left - 1:left + 1]
        half = (diameter + (straight_height if axis == 1 else 0)) / 2
        if max(abs(low - center[axis] + half),
               abs(high - center[axis] - half)) > slack:
            raise InvalidMesh(f"Bore at {center} expected width {2*half:g}, got limits {low:g}, {high:g}")
        widths.append(high - low)
    return widths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", type=Path, help="one or more STL files and one matching 3MF")
    parser.add_argument("--components", type=int, default=1)
    parser.add_argument("--bounds", nargs=6, type=float, metavar=("X0", "Y0", "Z0", "X1", "Y1", "Z1"))
    parser.add_argument("--deck", action="store_true", help="check all four 3.6 mm Yahboom holes inside the 6 mm deck")
    parser.add_argument("--bore", nargs=4, type=float, action="append", default=[],
                        metavar=("X", "Z", "DIAMETER", "Y"), help="check a jaw bore on a fixed Y plane")
    parser.add_argument("--slot", nargs=5, type=float, action="append", default=[],
                        metavar=("X", "Z", "DIAMETER", "STRAIGHT_HEIGHT", "Y"),
                        help="check a vertical round-ended pin slot on a fixed Y plane")
    parser.add_argument("--offset", nargs=4, action="append", default=[],
                        metavar=("STL_NAME", "DX", "DY", "DZ"), help="map an STL to its 3MF print position")
    args = parser.parse_args()

    stls = [p for p in args.files if p.suffix.lower() == ".stl"]
    archives = [p for p in args.files if p.suffix.lower() == ".3mf"]
    if not stls or len(archives) != 1 or len(stls) + 1 != len(args.files):
        parser.error("supply one or more STL files and exactly one matching 3MF")
    offsets = {filename: tuple(map(float, xyz)) for filename, *xyz in args.offset}
    if offsets.keys() - {path.name for path in stls}:
        parser.error("offset filename does not match an input STL")
    stl = []
    for path in stls:
        faces = read_stl(path)
        _, bounds, volumes = analyze(faces)
        print(f"{path.name} in its STL coordinates: bounds {bounds}, volume {sum(volumes):.3f} cubic mm.")
        if path.name in offsets:
            offset = offsets[path.name]
            faces = [tuple(tuple(a + b for a, b in zip(v, offset)) for v in face) for face in faces]
        stl.extend(faces)
    three_mf = read_3mf(archives[0])
    _, stl_bounds, stl_volumes = analyze(stl)
    _, mf_bounds, mf_volumes = analyze(three_mf)
    if len(stl_volumes) != args.components or len(mf_volumes) != args.components:
        raise InvalidMesh(f"Component counts STL/3MF: {len(stl_volumes)}/{len(mf_volumes)}; expected {args.components}")
    for a, b in zip(stl_volumes, mf_volumes):
        if not math.isclose(a, b, rel_tol=1e-5, abs_tol=0.001):
            raise InvalidMesh(f"STL/3MF component volumes differ: {a:g}, {b:g}")
    for bounds in [mf_bounds] + ([args.bounds] if args.bounds else []):
        if any(abs(a - b) > 0.003 for a, b in zip(stl_bounds, bounds)):
            raise InvalidMesh(f"Bounds mismatch {stl_bounds} vs {bounds}")
    compare_triangles(stl, three_mf)
    if args.deck:
        for z in (1.193, 3.071, 4.819):
            profile = cut(stl, 2, z)
            for center in product((-35.53212, 35.53212), repeat=2):
                bore_size(profile, center, 3.6)
        print("Four Yahboom bores passed X and Y chord checks at three deck heights.")
    for x, z, diameter, y in args.bore:
        widths = bore_size(cut(stl, 1, y), (x, z), diameter)
        print(f"At Y={y:g} mm, bore ({x:g},{z:g}) measures {widths[0]:.3f} by {widths[1]:.3f} mm.")
    for x, z, diameter, height, y in args.slot:
        widths = bore_size(cut(stl, 1, y), (x, z), diameter, height)
        print(f"At Y={y:g} mm, slot ({x:g},{z:g}) measures {widths[0]:.3f} by {widths[1]:.3f} mm.")
    print(f"{archives[0].name}: {len(stl)} matched oriented triangles, "
          f"{len(stl_volumes)} closed component(s), bounds {stl_bounds} mm, "
          f"volume(s) {', '.join(f'{v:.3f}' for v in stl_volumes)} cubic mm.")


if __name__ == "__main__":
    try:
        main()
    except (InvalidMesh, OSError, KeyError, ElementTree.ParseError) as exc:
        sys.exit(f"Verification failed: {exc}")
