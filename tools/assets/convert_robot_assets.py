#!/usr/bin/env python3
"""Generate link-local arm OBJ meshes, URDF metadata and five chassis groups."""

import argparse
from collections import defaultdict, deque
import hashlib
import json
import math
from pathlib import Path
import platform
import shutil
import statistics
import struct
import xml.etree.ElementTree as ET

from fetch_robot_assets import ARM, CHASSIS, REPO, relative_arm_path, verify_file


def subtract(a, b):
    return tuple(x - y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def normalized(a):
    length = math.sqrt(dot(a, a))
    if not math.isfinite(length) or length <= 1e-24:
        return None
    return tuple(x / length for x in a)


def ros_to_unity(v):
    return (-v[1], v[2], v[0])


def bounds(vertices):
    if not vertices:
        raise ValueError("Empty geometry")
    return [min(v[i] for v in vertices) for i in range(3)] + [max(v[i] for v in vertices) for i in range(3)]


def vector_attribute(element, name, fallback):
    result = [float(x) for x in (element.get(name, fallback) if element is not None else fallback).split()]
    if len(result) != 3 or not all(math.isfinite(x) for x in result):
        raise ValueError("Invalid URDF vector")
    return result


def origin(element):
    return {"origin_xyz": vector_attribute(element, "xyz", "0 0 0"),
            "origin_rpy": vector_attribute(element, "rpy", "0 0 0")}


def parse_urdf(package):
    root = ET.parse(package / "urdf/armpi_fpv.urdf").getroot()
    links, joints = [], []
    for link in root.findall("link"):
        item = {"name": link.get("name"), "visuals": []}
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                raise ValueError("The pinned package is expected to contain mesh visuals only")
            filename = mesh.get("filename", "")
            prefix = "package://armpi_fpv_description/"
            if not filename.startswith(prefix) or ".." in Path(filename[len(prefix):]).parts:
                raise ValueError("Unexpected URDF mesh URI: " + filename)
            color = visual.find("material/color")
            rgba = [float(x) for x in color.get("rgba").split()] if color is not None else [.7, .7, .7, 1]
            if len(rgba) != 4 or not all(math.isfinite(x) and 0 <= x <= 1 for x in rgba):
                raise ValueError("Invalid URDF display color")
            item["visuals"].append(dict(origin(visual.find("origin")),
                mesh="Arm/" + Path(filename).stem + ".obj", source_mesh=filename,
                scale=vector_attribute(mesh, "scale", "1 1 1"), rgba=rgba))
        links.append(item)
    for joint in root.findall("joint"):
        item = dict(origin(joint.find("origin")), name=joint.get("name"), type=joint.get("type"),
                    parent=joint.find("parent").get("link"), child=joint.find("child").get("link"),
                    axis=vector_attribute(joint.find("axis"), "xyz", "1 0 0"),
                    mimic_joint="", mimic_multiplier=1.0, mimic_offset=0.0)
        limit, mimic = joint.find("limit"), joint.find("mimic")
        if limit is not None:
            item.update(lower=float(limit.get("lower")), upper=float(limit.get("upper")))
        if mimic is not None:
            item.update(mimic_joint=mimic.get("joint"), mimic_multiplier=float(mimic.get("multiplier", "1")),
                        mimic_offset=float(mimic.get("offset", "0")))
        joints.append(item)
    names = {link["name"] for link in links}
    roots = names - {joint["child"] for joint in joints}
    if len(roots) != 1 or len({j["child"] for j in joints}) != len(joints):
        raise ValueError("URDF must be a single tree")
    for joint in joints:
        if joint["parent"] not in names or joint["child"] not in names:
            raise ValueError("Missing URDF parent/child link")
        if joint["mimic_joint"] and joint["mimic_joint"] not in {j["name"] for j in joints}:
            raise ValueError("Missing URDF mimic source")
    visited, pending = set(), list(roots)
    while pending:
        name = pending.pop()
        if name in visited:
            raise ValueError("Cyclic URDF")
        visited.add(name)
        pending.extend(j["child"] for j in joints if j["parent"] == name)
    if visited != names:
        raise ValueError("Disconnected URDF")
    return {"schema_version": 1, "source_commit": ARM["commit"], "root_link": roots.pop(), "links": links,
            "joints": joints, "mesh_coordinates": "Unity local metres: (-URDF Y, URDF Z, URDF X)",
            "joint_coordinates": "Raw URDF ROS xyz/rpy/axis; origin then local joint rotation; axial signs require handedness conversion",
            "package_directory": "armpi_fpv_descrption", "package_uri": "armpi_fpv_description",
            "mount_status": "provisional; FPV base and chassis mounting are not physically calibrated"}


def stl_mesh(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError("Truncated binary STL")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError("Pinned STL must use binary layout")
    vertices, faces, index = [], [], {}
    skipped = 0
    for offset in range(84, len(data), 50):
        record = struct.unpack_from("<12fH", data, offset)
        raw = [tuple(record[3 + i * 3:6 + i * 3]) for i in range(3)]
        if not all(math.isfinite(x) for vertex in raw for x in vertex):
            raise ValueError("Nonfinite STL vertex")
        computed = normalized(cross(subtract(raw[1], raw[0]), subtract(raw[2], raw[0])))
        if computed is None:
            skipped += 1
            continue
        stored = normalized(record[:3])
        if stored is not None and dot(computed, stored) < 0:
            raw[1], raw[2] = raw[2], raw[1]
        # M has determinant -1; reverse winding along with the coordinate reflection.
        transformed = [ros_to_unity(raw[i]) for i in (0, 2, 1)]
        face = []
        for vertex in transformed:
            if vertex not in index:
                index[vertex] = len(vertices)
                vertices.append(vertex)
            face.append(index[vertex])
        faces.append(tuple(face))
    return vertices, faces, {"source_triangles": count, "degenerate_triangles_skipped": skipped}


def write_obj(path, vertices, faces, name, material="asset"):
    path.parent.mkdir(parents=True, exist_ok=True)
    selected = sorted({index for face in faces for index in face})
    # Validate the coordinates that will actually be written. CAD sliver faces
    # can collapse after decimal export even when the full precision input is nonzero.
    rounded = {i: tuple(round(value, 10) for value in vertices[i]) for i in selected}
    remap = {old: new + 1 for new, old in enumerate(selected)}
    normals, normal_ids, output_faces = [], {}, []
    degenerate = 0
    for face in faces:
        a, b, c = [rounded[i] for i in face]
        normal = normalized(cross(subtract(b, a), subtract(c, a)))
        if normal is None:
            degenerate += 1
            continue
        key = tuple(round(x, 9) for x in normal)
        if key not in normal_ids:
            normal_ids[key] = len(normals) + 1
            normals.append(normal)
        output_faces.append((tuple(remap[i] for i in face), normal_ids[key]))
    if not output_faces:
        raise ValueError("No triangles in " + name)
    temporary = path.with_suffix(path.suffix + ".part")
    with temporary.open("w", encoding="ascii", newline="\n") as stream:
        stream.write("# Canonical Unity coordinates, metres. Local arm mesh / global chassis mesh; see JSON metadata.\n")
        stream.write("mtllib materials.mtl\n")
        for i in selected:
            stream.write("v %.10f %.10f %.10f\n" % rounded[i])
        for normal in normals:
            stream.write("vn %.9f %.9f %.9f\n" % normal)
        stream.write("o %s\nusemtl %s\ns off\n" % (name, material))
        for face, normal in output_faces:
            stream.write("f " + " ".join("%d//%d" % (i, normal) for i in face) + "\n")
    temporary.replace(path)
    return {"file": path.name, "vertices": len(selected), "triangles": len(output_faces),
            "degenerate_triangles_skipped": degenerate, "bounds": bounds([rounded[i] for i in selected]),
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def chassis_to_unity(point):
    box = CHASSIS["tight_bounds_mm"]
    cx, cy, floor = (box[0] + box[3]) / 2, (box[1] + box[4]) / 2, box[2]
    return ((point[0] - cx) * .001, (point[2] - floor) * .001, -(point[1] - cy) * .001)


def unity_to_chassis(point):
    box = CHASSIS["tight_bounds_mm"]
    cx, cy, floor = (box[0] + box[3]) / 2, (box[1] + box[4]) / 2, box[2]
    return (point[0] * 1000 + cx, -point[2] * 1000 + cy, point[1] * 1000 + floor)


def classify_chassis(solid_bounds):
    # Geometry, rather than file order, identifies the four outboard roller assemblies.
    plate = [box for box in solid_bounds.values() if box[4] - box[1] > 250 and box[3] - box[0] < 200]
    if len(plate) != 1:
        raise ValueError("Central 297mm chassis shell could not be identified")
    shell = plate[0]
    cx, cy = (shell[0] + shell[3]) / 2, (shell[1] + shell[4]) / 2
    hubs = {}
    for tag, box in solid_bounds.items():
        size = [box[i + 3] - box[i] for i in range(3)]
        center = [(box[i] + box[i + 3]) / 2 for i in range(3)]
        if 10 < size[0] < 18 and 51 < size[1] < 53 and 51 < size[2] < 53 and abs(center[0] - cx) > 100:
            name = ("Front" if center[1] < cy else "Rear") + ("Left" if center[0] < cx else "Right")
            if name in hubs:
                raise ValueError("Ambiguous wheel hub geometry")
            hubs[name] = (tag, center)
    if len(hubs) != 4:
        raise ValueError("Expected four 52mm coaxial hub candidates")
    groups = {name: [] for name in ("Body", "FrontLeft", "FrontRight", "RearLeft", "RearRight")}
    for tag, box in solid_bounds.items():
        center = [(box[i] + box[i + 3]) / 2 for i in range(3)]
        if shell[0] - 5 <= center[0] <= shell[3] + 5:
            groups["Body"].append(tag)
            continue
        name, (_, hub) = min(hubs.items(), key=lambda item: (center[0] - item[1][1][0]) ** 2 + (center[1] - item[1][1][1]) ** 2)
        if abs(center[1] - hub[1]) > 55 or abs(center[2] - hub[2]) > 55 or abs(center[0] - hub[0]) > 40:
            raise ValueError("Unclassified outboard CAD solid " + str(tag))
        groups[name].append(tag)
    if len(solid_bounds) != 255 or len(groups["Body"]) != 159 or any(len(groups[n]) != 24 for n in hubs):
        raise ValueError("Unexpected source decomposition; do not reuse an old solid-number mapping")
    pivots = {}
    for name, tags in groups.items():
        if name == "Body":
            pivots[name] = [0, 0, 0]
            continue
        _, hub = hubs[name]
        rollers = [solid_bounds[t] for t in tags if 35 < solid_bounds[t][3] - solid_bounds[t][0] < 37]
        if len(rollers) != 18:
            raise ValueError("Expected nine paired rollers around " + name)
        x = statistics.median((b[0] + b[3]) / 2 for b in rollers)
        pivots[name] = list(chassis_to_unity((x, hub[1], hub[2])))
    return groups, pivots


def orient_faces(vertices, faces):
    edges = defaultdict(list)
    for index, face in enumerate(faces):
        for a, b in zip(face, face[1:] + face[:1]):
            edges[min(a, b), max(a, b)].append((index, 1 if a < b else -1))
    adjacency = [[] for _ in faces]
    for adjacent in edges.values():
        if len(adjacent) == 2:
            (a, sa), (b, sb) = adjacent
            adjacency[a].append((b, -sa * sb))
            adjacency[b].append((a, -sa * sb))
    flags, components = [0] * len(faces), []
    for seed in range(len(faces)):
        if flags[seed]:
            continue
        flags[seed], pending, component = 1, [seed], []
        while pending:
            i = pending.pop()
            component.append(i)
            for j, relation in adjacency[i]:
                wanted = flags[i] * relation
                if flags[j] and flags[j] != wanted:
                    raise ValueError("Conflicting surface orientation")
                if not flags[j]:
                    flags[j] = wanted
                    pending.append(j)
        components.append(component)
    result = [(a, c, b) if flag < 0 else (a, b, c) for (a, b, c), flag in zip(faces, flags)]
    for component in components:
        volume = sum(dot(vertices[result[i][0]], cross(vertices[result[i][1]], vertices[result[i][2]])) / 6 for i in component)
        if volume < 0:
            for i in component:
                a, b, c = result[i]
                result[i] = (a, c, b)
    return result, {"open_edges": sum(len(x) == 1 for x in edges.values()),
                    "nonmanifold_edges": sum(len(x) > 2 for x in edges.values()), "connected_shells": len(components)}


def load_chassis_preview(directory):
    path = directory / CHASSIS["approved_preview_cache"]["file"]
    if hashlib.sha256(path.read_bytes()).hexdigest() != CHASSIS["approved_preview_cache"]["sha256"]:
        raise ValueError("Unrecognized chassis preview cache; regenerate from verified STEP")
    info = json.loads((directory / "conversion_info.json").read_text(encoding="utf-8"))
    if info["source_sha256"] != CHASSIS["sha256"] or info["converter"] != "Gmsh 4.15.2":
        raise ValueError("Preview provenance does not match the pinned CAD/converter")
    vertices, solids, active = [], {}, None
    with Path(path).open(encoding="ascii") as stream:
        for line in stream:
            if line.startswith("v "):
                vertices.append(tuple(float(x) for x in line.split()[1:4]))
            elif line.startswith("o "):
                active = int(line.split()[1].rsplit("_", 1)[1])
                solids[active] = []
            elif line.startswith("f "):
                face = tuple(int(x.split("/")[0]) - 1 for x in line.split()[1:])
                if len(face) != 3 or active is None:
                    raise ValueError("Unexpected preview OBJ layout")
                solids[active].append(face)
    source_bounds = {tag: bounds([unity_to_chassis(vertices[i]) for face in faces for i in face]) for tag, faces in solids.items()}
    return vertices, solids, source_bounds, {"converter": "Gmsh 4.15.2", "mode": "verified approved mesh cache",
                                            "preview_sha256": CHASSIS["approved_preview_cache"]["sha256"]}


def mesh_chassis(step):
    try:
        import gmsh
    except ImportError as error:
        raise ValueError("Gmsh 4.15.2 is needed for STEP conversion, or pass --chassis-preview-cache") from error
    if gmsh.__version__ != "4.15.2":
        raise ValueError("Use pinned Gmsh 4.15.2; solid identifiers must not be reused across unreviewed converter versions")
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.NumThreads", 4)
        gmsh.option.setNumber("Geometry.OCCBoundsUseStl", 1)
        gmsh.model.occ.importShapes(str(step))
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMin", .3)
        gmsh.option.setNumber("Mesh.MeshSizeMax", 4)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
        gmsh.option.setNumber("Mesh.MinimumCirclePoints", 12)
        gmsh.option.setNumber("Mesh.ElementOrder", 1)
        print("Verified STEP imported; tessellating visual surfaces.", flush=True)
        gmsh.model.mesh.generate(2)
        tags, coords, _ = gmsh.model.mesh.getNodes()
        indices = {int(tag): i for i, tag in enumerate(tags)}
        source = [tuple(float(v) for v in coords[i:i + 3]) for i in range(0, len(coords), 3)]
        vertices = [chassis_to_unity(v) for v in source]
        solids, solid_bounds, topology = {}, {}, {}
        for dim, tag in gmsh.model.getEntities(3):
            faces, seen = [], set()
            for _, signed_surface in gmsh.model.getBoundary([(dim, tag)], oriented=True):
                surface = abs(signed_surface)
                if surface in seen:
                    continue
                seen.add(surface)
                kinds, _, node_lists = gmsh.model.mesh.getElements(2, surface)
                count = 0
                for kind, nodes in zip(kinds, node_lists):
                    if kind != 2:
                        raise ValueError("Unexpected nontriangle tessellation")
                    for i in range(0, len(nodes), 3):
                        face = tuple(indices[int(n)] for n in nodes[i:i + 3])
                        if len(set(face)) == 3:
                            faces.append(face)
                            count += 1
                if not count:
                    raise ValueError("Missing tessellated CAD surface " + str(surface))
            faces, check = orient_faces(vertices, faces)
            solids[tag] = faces
            solid_bounds[tag] = bounds([source[i] for face in faces for i in face])
            topology[tag] = check
        return vertices, solids, solid_bounds, {"converter": "Gmsh " + gmsh.__version__, "mode": "STEP surface regeneration",
            "mesh_options": {"minimum_mm": .3, "maximum_mm": 4, "circle_points": 12}, "solid_topology": topology}
    finally:
        gmsh.finalize()


def convert(source, output, chassis_preview_cache=None, unity_output=None, arm_only=False):
    package = source / "arm/armpi_fpv_descrption"
    for entry in ARM["files"]:
        verify_file(package / relative_arm_path(entry), entry)
    metadata = parse_urdf(package)
    output.mkdir(parents=True, exist_ok=True)
    arm_stats = []
    colors = {Path(v["mesh"]).stem: v["rgba"] for link in metadata["links"] for v in link["visuals"]}
    for mesh in sorted((package / "meshes").glob("*.STL")):
        vertices, faces, stats = stl_mesh(mesh)
        stats.update(write_obj(output / "Arm" / (mesh.stem + ".obj"), vertices, faces, mesh.stem, mesh.stem))
        arm_stats.append(stats)
    material = "# Display colors from pinned upstream URDF; no textures.\n"
    for name, rgba in colors.items():
        material += "newmtl %s\nKd %.6f %.6f %.6f\nd %.6f\n\n" % (name, *rgba)
    (output / "Arm/materials.mtl").write_text(material, encoding="ascii")
    (output / "arm_urdf.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    chassis_stats = None
    if not arm_only:
        step = source / "chassis/Mecanum-Wheel_Chassis.stp"
        verify_file(step, CHASSIS, True)
        vertices, solids, solid_bounds, conversion = load_chassis_preview(chassis_preview_cache) if chassis_preview_cache else mesh_chassis(step)
        groups, pivots = classify_chassis(solid_bounds)
        group_metadata = []
        for name, tags in groups.items():
            faces = [face for tag in tags for face in solids[tag]]
            stats = write_obj(output / "Chassis" / (name + ".obj"), vertices, faces, name)
            group_metadata.append(dict(stats, name=name, mesh="Chassis/" + name + ".obj", pivot_xyz=pivots[name],
                axis_xyz=[1, 0, 0], source_solids=tags,
                evidence="Central 297mm shell / four coaxial 52mm hubs and nine paired rollers per wheel; inboard motors stay Body",
                status="provisional display front and hardware motor assignment; geometry-derived wheel axis"))
        (output / "Chassis/materials.mtl").write_text("newmtl asset\nKd 0.72 0.72 0.72\nd 1\n", encoding="ascii")
        box = CHASSIS["tight_bounds_mm"]
        cx, cy, floor = (box[0] + box[3]) / 2, (box[1] + box[4]) / 2, box[2]
        chassis_stats = {"schema_version": 1, "source_sha256": CHASSIS["sha256"] , "source_units": "mm",
            "output_units": "metres", "vertices_are": "canonical GLOBAL chassis coordinates; wheel mesh children translate by -pivot_xyz",
            "front_status": CHASSIS["front_convention"] , "source_to_unity_matrix":
                [[.001, 0, 0, -cx * .001], [0, 0, .001, -floor * .001], [0, -.001, 0, cy * .001], [0, 0, 0, 1]],
            "converter": conversion, "groups": group_metadata,
            "solid_geometry_evidence": [{"tag": tag, "bbox_mm": solid_bounds[tag]} for tag in sorted(solid_bounds)],
            "geometry_fingerprint": hashlib.sha256(json.dumps(solid_bounds, sort_keys=True).encode()).hexdigest(),
            "visual_only": True, "collision_mesh": False}
        (output / "chassis_groups.json").write_text(json.dumps(chassis_stats, indent=2) + "\n", encoding="utf-8")
    sources = json.loads((source / "ASSET_SOURCES.json").read_text(encoding="utf-8"))
    sources["conversion"] = {"pipeline_version": 1, "python_version": platform.python_version(),
        "pipeline_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "python": "standard library; Gmsh 4.15.2 for STEP regeneration",
        "arm": {"meshes": arm_stats, "units": "metres unchanged", "source_to_unity": "(-Y,Z,X)",
                "source_to_unity_matrix": [[0, -1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1]],
                "visual_origins_baked": False, "triangle_count": sum(x["triangles"] for x in arm_stats)},
        "chassis": {"manifest": "chassis_groups.json", "converter": chassis_stats["converter"]} if chassis_stats else None}
    (output / "ASSET_SOURCES.json").write_text(json.dumps(sources, indent=2) + "\n", encoding="utf-8")
    if unity_output is not None:
        for path in output.rglob("*"):
            if not path.is_file() or path.suffix not in (".obj", ".mtl", ".json"):
                continue
            destination = unity_output / path.relative_to(output)
            destination.parent.mkdir(parents=True, exist_ok=True)
            if not destination.is_file() or path.read_bytes() != destination.read_bytes():
                shutil.copyfile(path, destination)
    return {"arm_meshes": len(arm_stats), "arm_triangles": sum(x["triangles"] for x in arm_stats),
            "chassis_groups": len(chassis_stats["groups"]) if chassis_stats else 0,
            "chassis_triangles": sum(x["triangles"] for x in chassis_stats["groups"]) if chassis_stats else 0}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=REPO / ".local/robot_assets/source")
    parser.add_argument("--output", type=Path, default=REPO / ".local/robot_assets/generated")
    parser.add_argument("--chassis-preview-cache", type=Path, help="Verified earlier approved Gmsh4.15.2 OBJ cache directory")
    parser.add_argument("--unity-output", type=Path)
    parser.add_argument("--arm-only", action="store_true")
    args = parser.parse_args()
    try:
        print(json.dumps(convert(args.source, args.output, args.chassis_preview_cache, args.unity_output, args.arm_only)))
    except (OSError, ValueError) as error:
        parser.exit(1, "Asset conversion failed: %s\n" % error)


if __name__ == "__main__":
    main()
