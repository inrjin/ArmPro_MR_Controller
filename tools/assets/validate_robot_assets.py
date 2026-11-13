#!/usr/bin/env python3
"""Validate generated OBJ geometry, source checksums and chassis group conservation."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from fetch_robot_assets import ARM, CHASSIS, REPO, relative_arm_path, verify_file
from convert_robot_assets import bounds, cross, dot, normalized, subtract


def validate_obj(path):
    vertices, normals, triangles, edges = [], [], 0, Counter()
    minimum_alignment = 1.0
    with Path(path).open(encoding="ascii") as stream:
        for line in stream:
            if line.startswith("v ") or line.startswith("vn "):
                value = tuple(float(x) for x in line.split()[1:])
                if len(value) != 3 or not all(math.isfinite(x) for x in value):
                    raise ValueError("Invalid OBJ vector: " + str(path))
                (vertices if line.startswith("v ") else normals).append(value)
            elif line.startswith("f "):
                values = [part.split("/") for part in line.split()[1:]]
                if len(values) != 3 or any(len(part) != 3 or not part[2] for part in values):
                    raise ValueError("Expected triangles with explicit normals")
                vertex_ids, normal_ids = [int(part[0]) - 1 for part in values], [int(part[2]) - 1 for part in values]
                if any(i < 0 or i >= len(vertices) for i in vertex_ids) or any(i < 0 or i >= len(normals) for i in normal_ids):
                    raise ValueError("OBJ index out of range")
                a, b, c = [vertices[i] for i in vertex_ids]
                actual = normalized(cross(subtract(b, a), subtract(c, a)))
                if actual is None:
                    raise ValueError("Degenerate generated OBJ face")
                for index in normal_ids:
                    expected = normalized(normals[index])
                    alignment = dot(actual, expected) if expected is not None else -1
                    minimum_alignment = min(minimum_alignment, alignment)
                    if alignment < .95:
                        raise ValueError("OBJ face winding disagrees with stored normal")
                for first, second in zip(vertex_ids, vertex_ids[1:] + vertex_ids[:1]):
                    edges[min(first, second), max(first, second)] += 1
                triangles += 1
    if not triangles:
        raise ValueError("No OBJ triangles")
    return {"file": Path(path).name, "vertices": len(vertices), "triangles": triangles,
            "bounds": bounds(vertices), "minimum_normal_alignment": minimum_alignment,
            "open_edges": sum(count == 1 for count in edges.values()),
            "nonmanifold_edges": sum(count > 2 for count in edges.values()),
            "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}


def validate(source, generated):
    for entry in ARM["files"]:
        verify_file(source / "arm/armpi_fpv_descrption" / relative_arm_path(entry), entry)
    verify_file(source / "chassis/Mecanum-Wheel_Chassis.stp", CHASSIS, True)
    manifest = json.loads((generated / "ASSET_SOURCES.json").read_text(encoding="utf-8"))
    chassis = json.loads((generated / "chassis_groups.json").read_text(encoding="utf-8"))
    arm = json.loads((generated / "arm_urdf.json").read_text(encoding="utf-8"))
    if arm["source_commit"] != ARM["commit"] or chassis["source_sha256"] != CHASSIS["sha256"]:
        raise ValueError("Generated source provenance mismatch")
    tags = [tag for group in chassis["groups"] for tag in group["source_solids"]]
    if len(tags) != 255 or len(set(tags)) != 255:
        raise ValueError("Missing or duplicate source CAD solids in groups")
    if {group["name"] for group in chassis["groups"]} != {"Body", "FrontLeft", "FrontRight", "RearLeft", "RearRight"}:
        raise ValueError("Incomplete chassis logical groups")
    meshes = []
    for group in manifest["conversion"]["arm"]["meshes"]:
        result = validate_obj(generated / "Arm" / group["file"])
        if result["sha256"] != group["sha256"] or result["triangles"] != group["triangles"]:
            raise ValueError("Generated arm mesh changed after conversion")
        meshes.append(dict(result, kind="arm"))
    for group in chassis["groups"]:
        result = validate_obj(generated / group["mesh"])
        if result["sha256"] != group["sha256"] or result["triangles"] != group["triangles"]:
            raise ValueError("Generated chassis mesh changed after conversion")
        meshes.append(dict(result, kind="chassis"))
    arm_triangles = sum(x["triangles"] for x in meshes if x["kind"] == "arm")
    if arm_triangles != 216836:
        raise ValueError("The pinned arm source triangle count changed")
    return {"verified_arm_source_files": len(ARM["files"]), "step_sha256": CHASSIS["sha256"],
            "mesh_files": len(meshes), "arm_triangles": arm_triangles,
            "chassis_triangles": sum(x["triangles"] for x in meshes if x["kind"] == "chassis"),
            "all_vertices_normals_finite": True, "all_faces_non_degenerate": True,
            "all_face_indices_valid": True, "source_solids_partitioned_once": 255,
            "visual_only": True, "collision_mesh_validated": False, "unity_editor_tested": False,
            "files": meshes}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=REPO / ".local/robot_assets/source")
    parser.add_argument("--generated", type=Path, default=REPO / ".local/robot_assets/generated")
    parser.add_argument("--report", type=Path, default=REPO / "TestResults/robot_assets/validation.json")
    args = parser.parse_args()
    result = validate(args.source, args.generated)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in result.items() if key != "files"}))


if __name__ == "__main__":
    main()
