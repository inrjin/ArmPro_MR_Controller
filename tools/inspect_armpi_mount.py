#!/usr/bin/env python3
"""Read original FPV STL and canonical chassis OBJ to audit mounting planes.

The result is a CAD-derived preview reference, never a physical calibration.
No source geometry, Unity assets, hardware, or network state is modified.
"""

import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import struct


def stl_triangles(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + count * 50:
        raise ValueError("Expected the verified binary STL")
    for index in range(count):
        values = struct.unpack_from("<12f", data, 84 + index * 50)
        yield values[3:6], values[6:9], values[9:12]


def obj_triangles(path):
    vertices = []
    with path.open() as stream:
        for line in stream:
            if line.startswith("v "):
                vertices.append(tuple(map(float, line.split()[1:])))
            elif line.startswith("f "):
                indices = [int(value.split("/")[0]) - 1 for value in line.split()[1:]]
                if len(indices) != 3:
                    raise ValueError("Expected canonical triangular OBJ")
                yield tuple(vertices[index] for index in indices)


def planes(reader, path, height_axis, horizontal_axes):
    result = defaultdict(lambda: {"area_m2": 0, "triangles": 0,
                                  "bounds_min": [float("inf")] * 2,
                                  "bounds_max": [float("-inf")] * 2})
    x, y = horizontal_axes
    for triangle in reader(path):
        if max(point[height_axis] for point in triangle) - min(point[height_axis] for point in triangle) > 1e-7:
            continue
        a, b, c = triangle
        area = abs((b[x] - a[x]) * (c[y] - a[y]) - (b[y] - a[y]) * (c[x] - a[x])) / 2
        height = round(sum(point[height_axis] for point in triangle) / 3, 7)
        plane = result[height]
        plane["area_m2"] += area
        plane["triangles"] += 1
        for point in triangle:
            for axis, component in enumerate(horizontal_axes):
                plane["bounds_min"][axis] = min(plane["bounds_min"][axis], point[component])
                plane["bounds_max"][axis] = max(plane["bounds_max"][axis], point[component])
    return [{"height_m": height, **value}
            for height, value in sorted(result.items(), key=lambda item: item[1]["area_m2"], reverse=True)[:12]]


def boundary_loops(reader, path, height, height_axis, horizontal_axes):
    edges = Counter()
    for triangle in reader(path):
        if not all(abs(point[height_axis] - height) < 1e-7 for point in triangle):
            continue
        points = [tuple(round(point[axis], 7) for axis in horizontal_axes) for point in triangle]
        for first, second in ((0, 1), (1, 2), (2, 0)):
            edges[tuple(sorted((points[first], points[second])))] += 1
    graph = defaultdict(set)
    for (first, second), count in edges.items():
        if count == 1:
            graph[first].add(second)
            graph[second].add(first)
    visited = set()
    result = []
    for point in graph:
        if point in visited:
            continue
        pending, points = [point], []
        while pending:
            current = pending.pop()
            if current in visited:
                continue
            visited.add(current)
            points.append(current)
            pending.extend(graph[current] - visited)
        if len(points) < 6:
            continue
        minimum = [min(point[axis] for point in points) for axis in (0, 1)]
        maximum = [max(point[axis] for point in points) for axis in (0, 1)]
        result.append({"vertices": len(points), "center_m": [(lo + hi) / 2 for lo, hi in zip(minimum, maximum)],
                       "size_m": [hi - lo for lo, hi in zip(minimum, maximum)],
                       "vertex_degrees": sorted({len(graph[point]) for point in points})})
    return sorted(result, key=lambda item: item["vertices"], reverse=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fpv-base-stl", type=Path, required=True)
    parser.add_argument("--chassis-body-obj", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    arm = planes(stl_triangles, args.fpv_base_stl, 2, (0, 1))
    chassis = planes(obj_triangles, args.chassis_body_obj, 1, (0, 2))
    underside = min(arm[:2], key=lambda plane: plane["height_m"])["height_m"]
    deck = max(chassis[:2], key=lambda plane: plane["height_m"])["height_m"]
    arm_loops = boundary_loops(stl_triangles, args.fpv_base_stl, underside, 2, (0, 1))
    chassis_loops = boundary_loops(obj_triangles, args.chassis_body_obj, deck, 1, (0, 2))
    main_plate = arm_loops[0]
    # URDF Rz(-pi/2), then ROS->Unity: (raw_x, raw_z, raw_y).
    candidate = [-main_plate["center_m"][0], deck + .008 - underside, -main_plate["center_m"][1]]
    result = {
        "schema_version": 1,
        "source_kind": "CAD-derived manufacturer assembly reference; not physical measurement",
        "sources": {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                    for path in (args.fpv_base_stl, args.chassis_body_obj)},
        "factory_full_base_reference": "https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/_static/media/chapter_1/section_2_1/07.jpg",
        "factory_spacer_reference": "https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/_static/media/chapter_1/section_2_1/01.jpg",
        "factory_spacer_length_m": .008,
        "fpv_horizontal_planes_raw_urdf": arm,
        "chassis_horizontal_planes_canonical_unity": chassis,
        "fpv_mainplate_boundary_loops_xy": arm_loops,
        "chassis_deck_boundary_loops_xz": chassis_loops,
        "candidate_mount_xyz_unity_m": candidate,
        "candidate_mount_rotation_unity_degrees": [0, 0, 0],
        "basis": ["Main FPV plate underside at raw URDF z=0 and thickness 2mm",
                  "Dominant chassis deck upper surface, excluding small hardware bounding-box maxima",
                  "Factory 8mm double-pass M4 spacer length",
                  "Horizontal centering of the FPV mainplate on the canonical overall chassis footprint"],
        "assumptions": ["Upper plate and chassis mounting deck are parallel",
                        "8mm spacers seat on the identified upper deck plane",
                        "Horizontal centering is a preview alignment, not a matched-hole calibration"],
        "hole_alignment_verified": False,
        "mount_verified_by_physical_measurement": False,
        "warning": "Multiple slots/hole patterns and chassis/FPV version differences prevent a unique validated bolt correspondence from these planar meshes alone.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print("CAD-derived preview mount (Unity metres):", candidate)
    print("Hole alignment and physical transform remain unverified:", args.output)


if __name__ == "__main__":
    main()
