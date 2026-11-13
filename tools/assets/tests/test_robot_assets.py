import hashlib
import io
import math
from pathlib import Path
import random
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fetch_robot_assets as fetch
import convert_robot_assets as convert
import validate_robot_assets as validate


def expected(data):
    return {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
            "git_blob_sha1": hashlib.sha1(("blob %d\0" % len(data)).encode() + data).hexdigest()}


class Response(io.BytesIO):
    def geturl(self):
        return "https://example.invalid/asset"


class SourceVerificationTests(unittest.TestCase):
    def test_matching_size_does_not_hide_changed_sha_or_git_blob(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "asset"
            path.write_bytes(b"original")
            reference = expected(b"original")
            fetch.verify_file(path, reference)
            path.write_bytes(b"modified")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                fetch.verify_file(path, reference)
            path.write_bytes(b"original")
            reference["git_blob_sha1"] = "0" * 40
            with self.assertRaisesRegex(ValueError, "Git blob"):
                fetch.verify_file(path, reference)

    def test_step_extension_and_matching_html_hash_are_not_enough(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "chassis.stp"
            data = b"<html>Google sign-in required</html>"
            path.write_bytes(data)
            with self.assertRaisesRegex(ValueError, "Not a STEP"):
                fetch.verify_file(path, expected(data), step=True)

    def test_pinned_path_cannot_escape_package(self):
        for path in ["/tmp/evil", "src/armpi_fpv_descrption/../evil", "src/another_package/file"]:
            with self.subTest(path=path), self.assertRaises(ValueError):
                fetch.relative_arm_path({"path": path})

    def test_failed_download_never_becomes_normal_cache(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "asset"
            with patch.object(fetch.urllib.request, "urlopen", return_value=Response(b"modified")):
                with self.assertRaises(ValueError):
                    fetch.download_verified("https://example.invalid/asset", target, expected(b"original"))
            self.assertFalse(target.exists())
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_interrupted_download_removes_partial_file(self):
        class Interrupted(Response):
            reads = 0

            def read(self, size=-1):
                self.reads += 1
                if self.reads > 1:
                    raise OSError("network interrupted")
                return super().read(size)

        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "asset"
            with patch.object(fetch.urllib.request, "urlopen", return_value=Interrupted(b"x" * 6000)):
                with self.assertRaises(OSError):
                    fetch.download_verified("https://example.invalid/asset", target, expected(b"x" * 6000))
            self.assertFalse(target.exists())
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_download_only_commits_after_verification(self):
        data = b"ISO-10303-21;\nHEADER;\nENDSEC;\nEND-ISO-10303-21;"
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "asset.stp"
            with patch.object(fetch.urllib.request, "urlopen", return_value=Response(data)):
                fetch.download_verified("https://example.invalid/asset", target, expected(data), step=True)
            self.assertEqual(target.read_bytes(), data)
            self.assertEqual(len(list(Path(directory).iterdir())), 1)

    def test_verify_only_uses_existing_source_without_network_or_writes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "existing"
            source.write_bytes(b"pinned")
            with patch.object(fetch.urllib.request, "urlopen", side_effect=AssertionError("Unexpected network")):
                fetch.acquire(root / "cache/sub/file", root / "output/sub/file", expected(b"pinned"), source, verify_only=True)
            self.assertEqual(list(root.iterdir()), [source])

    def test_corrupt_cache_is_reported_instead_of_replaced_silently(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            cache, source = root / "cache", root / "source"
            cache.write_bytes(b"broken")
            source.write_bytes(b"pinned")
            with self.assertRaises(ValueError):
                fetch.acquire(cache, root / "output", expected(b"pinned"), source)
            self.assertEqual(cache.read_bytes(), b"broken")

    def test_confirmation_only_accepts_public_download_endpoint(self):
        parser = fetch.PublicConfirmation()
        parser.feed('<form action="https://accounts.google.com/login"><input type="hidden" name="id" value="x"></form>')
        self.assertIsNone(parser.action)
        parser.feed('<form action="https://drive.usercontent.google.com/download"><input type="hidden" name="id" value="public"></form>')
        self.assertEqual(parser.fields, {"id": "public"})


def box(center, size):
    return [center[i] - size[i] / 2 for i in range(3)] + [center[i] + size[i] / 2 for i in range(3)]


def synthetic_solids():
    # Permute IDs so classification cannot rely on imported volume numbering.
    parts = [box((0, 0, 0), (140, 297, 49))]
    parts.extend(box((0, 0, 0), (1, 1, 1)) for _ in range(158))
    for side in (-1, 1):
        for y in (-100, 100):
            parts.append(box((side * 115, y, 0), (14, 52, 52)))
            for i in range(18):
                angle = (i // 2) * 2 * math.pi / 9
                parts.append(box((side * 105, y + 39 * math.sin(angle), 39 * math.cos(angle)), (36, 15, 15)))
            parts.extend(box((side * 96, y, 0), (10, 10, 10)) for _ in range(5))
    identifiers = list(range(1001, 1001 + len(parts)))
    random.Random(42).shuffle(identifiers)
    return dict(zip(identifiers, parts))


class GeometryTests(unittest.TestCase):
    def test_decimal_export_omits_collapsed_cad_sliver_and_records_it(self):
        vertices = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1e-12, 0, 0)]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mesh.obj"
            stats = convert.write_obj(path, vertices, [(0, 1, 2), (0, 3, 2)], "test")
            self.assertEqual(stats["triangles"], 1)
            self.assertEqual(stats["degenerate_triangles_skipped"], 1)
            self.assertEqual(validate.validate_obj(path)["triangles"], 1)

    def test_obj_validator_rejects_bad_indices_and_reversed_normals(self):
        content = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//1\n"
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mesh.obj"
            path.write_text(content)
            self.assertEqual(validate.validate_obj(path)["triangles"], 1)
            path.write_text(content.replace("3//1", "4//1"))
            with self.assertRaisesRegex(ValueError, "index"):
                validate.validate_obj(path)
            path.write_text(content.replace("vn 0 0 1", "vn 0 0 -1"))
            with self.assertRaisesRegex(ValueError, "winding"):
                validate.validate_obj(path)

    def test_geometry_groups_rollers_hub_and_fittings_without_using_solid_order(self):
        solids = synthetic_solids()
        groups, pivots = convert.classify_chassis(solids)
        self.assertEqual(len(groups["Body"]), 159)
        self.assertEqual(sorted(len(v) for v in groups.values()), [24, 24, 24, 24, 159])
        all_tags = [tag for tags in groups.values() for tag in tags]
        self.assertEqual(len(set(all_tags)), 255)
        self.assertEqual(set(all_tags), set(solids))
        self.assertLess(pivots["FrontLeft"][0], 0)
        self.assertGreater(pivots["FrontRight"][0], 0)
        self.assertGreater(pivots["FrontLeft"][2], 0)
        self.assertLess(pivots["RearLeft"][2], 0)

    def test_geometry_mapping_fails_closed_when_hub_or_roller_evidence_changes(self):
        solids = synthetic_solids()
        hub = next(tag for tag, b in solids.items() if abs((b[4] - b[1]) - 52) < .001)
        solids[hub] = box((115, 100, 0), (14, 60, 60))
        with self.assertRaisesRegex(ValueError, "four"):
            convert.classify_chassis(solids)

    def test_chassis_unit_transform_and_inverse_preserve_world_pose(self):
        point = (-106.66, -86.61, 1.878)
        local = convert.chassis_to_unity(point)
        actual = convert.unity_to_chassis(local)
        for before, after in zip(point, actual):
            self.assertAlmostEqual(before, after, places=10)
        pivot = (.1, .05, .1)
        mesh_local = tuple(local[i] - pivot[i] for i in range(3))
        self.assertEqual(tuple(mesh_local[i] + pivot[i] for i in range(3)), local)

    def test_stl_axis_reflection_reverses_winding_and_preserves_metres(self):
        record = struct.pack("<12fH", 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "link.STL"
            path.write_bytes(b" " * 80 + struct.pack("<I", 1) + record)
            vertices, faces, stats = convert.stl_mesh(path)
        self.assertEqual(vertices[0], (0.0, 0.0, 1.0))
        a, b, c = [vertices[i] for i in faces[0]]
        normal = convert.normalized(convert.cross(convert.subtract(b, a), convert.subtract(c, a)))
        wanted = convert.normalized(convert.ros_to_unity((1, 1, 1)))
        self.assertGreater(convert.dot(normal, wanted), .999999)
        self.assertEqual(stats["source_triangles"], 1)
        self.assertEqual(stats["degenerate_triangles_skipped"], 0)

    def test_degenerate_stl_triangle_is_explicitly_counted(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "link.STL"
            path.write_bytes(b" " * 80 + struct.pack("<I", 1) + struct.pack("<12fH", *([0] * 12), 0))
            _, faces, stats = convert.stl_mesh(path)
            self.assertFalse(faces)
            self.assertEqual(stats["degenerate_triangles_skipped"], 1)

    def test_urdf_parent_axis_origin_and_mimic_are_preserved_without_mesh_baking(self):
        xml = '''<robot name="sample"><link name="root"/><link name="finger"/><link name="other"/>
            <joint name="drive" type="revolute"><parent link="root"/><child link="finger"/>
            <origin xyz="0 .02 .03" rpy=".1 .2 .3"/><axis xyz="0 0 -1"/>
            <limit lower="-1" upper="1"/></joint>
            <joint name="follow" type="continuous"><parent link="finger"/><child link="other"/>
            <mimic joint="drive" multiplier="-1" offset=".2"/></joint></robot>'''
        with tempfile.TemporaryDirectory() as directory:
            package = Path(directory)
            (package / "urdf").mkdir()
            (package / "urdf/armpi_fpv.urdf").write_text(xml)
            result = convert.parse_urdf(package)
        self.assertEqual(result["root_link"], "root")
        self.assertEqual(result["joints"][0]["origin_xyz"], [0, .02, .03])
        self.assertEqual(result["joints"][0]["origin_rpy"], [.1, .2, .3])
        self.assertEqual(result["joints"][0]["axis"], [0, 0, -1])
        self.assertEqual(result["joints"][1]["parent"], "finger")
        self.assertEqual(result["joints"][1]["mimic_multiplier"], -1)
        self.assertEqual(result["joints"][1]["mimic_offset"], .2)

    def test_surface_winding_repairs_conflicting_face_directions(self):
        vertices = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
        faces = [(0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3)]
        fixed, stats = convert.orient_faces(vertices, faces)
        volume = sum(convert.dot(vertices[a], convert.cross(vertices[b], vertices[c])) / 6 for a, b, c in fixed)
        self.assertAlmostEqual(volume, 1 / 6)
        self.assertEqual(stats["open_edges"], 0)
        self.assertEqual(stats["nonmanifold_edges"], 0)


if __name__ == "__main__":
    unittest.main()
